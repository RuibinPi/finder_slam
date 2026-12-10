#include "slamcar/step_search.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace slamcar {
namespace {

constexpr double two_pi = 6.283185307179586;

std::size_t cellCount(const OccupancyGrid& map) {
    const auto& spec = map.spec();
    return static_cast<std::size_t>(spec.width) * spec.height;
}

NavigationConfig navigationConfig(const StepConfig& config) {
    NavigationConfig navigation;
    navigation.max_linear = config.max_linear;
    navigation.scan_angular = config.scan_angular;
    navigation.robot_clearance = config.robot_clearance;
    navigation.external_observation = true;
    return navigation;
}

}  // namespace

const char* stepPhaseName(StepPhase phase) {
    switch (phase) {
        case StepPhase::WaitingForPose: return "waiting_for_pose";
        case StepPhase::StoppingBeforeScan: return "stopping_before_scan";
        case StepPhase::Scanning: return "scanning";
        case StepPhase::StoppingAfterScan: return "stopping_after_scan";
        case StepPhase::WaitingForSnapshot: return "waiting_for_snapshot";
        case StepPhase::WaitingForFreeMap: return "waiting_for_free_map";
        case StepPhase::Planning: return "planning";
        case StepPhase::Following: return "following";
        case StepPhase::StoppingForTarget: return "stopping_for_target";
        case StepPhase::Arrived: return "arrived";
        case StepPhase::Finished: return "finished";
        case StepPhase::TargetUnreachable: return "target_unreachable";
        case StepPhase::Blocked: return "blocked";
        case StepPhase::ScanTimeout: return "scan_timeout";
        case StepPhase::SnapshotTimeout: return "snapshot_timeout";
    }
    return "unknown";
}

StepSearch::StepSearch(GridSpec spec, StepConfig config)
    : config_(config), map_(spec), mission_(map_, navigationConfig(config)),
      obstacles_(cellCount(map_)) {
    const std::array<double, 3> times{{config.settle_seconds, config.observation_timeout,
                                      config.snapshot_timeout}};
    if (!std::all_of(times.begin(), times.end(), [](double value) {
        return std::isfinite(value) && value > 0.0;
    })) throw std::invalid_argument("Scan and settling times must be positive and finite");
}

bool StepSearch::terminal() const {
    return phase_ == StepPhase::Arrived || phase_ == StepPhase::Finished ||
        phase_ == StepPhase::TargetUnreachable || phase_ == StepPhase::Blocked ||
        phase_ == StepPhase::ScanTimeout || phase_ == StepPhase::SnapshotTimeout;
}

const std::vector<Cell>& StepSearch::path() const {
    static const std::vector<Cell> empty;
    return phase_ == StepPhase::Following ? mission_.path() : empty;
}

void StepSearch::changePhase(StepPhase phase, double elapsed) {
    phase_ = phase;
    phase_start_ = elapsed;
}

void StepSearch::setKnownMap(std::vector<Occupancy> cells) {
    if (cells.size() != cellCount(map_)) throw std::invalid_argument("Invalid free-map dimensions");
    // 保留最新的可通行范围，由下一次停车建图时采用。
    known_ = std::move(cells);
}

void StepSearch::rebuildMap() {
    const auto& spec = map_.spec();
    // 快照覆盖上一轮的障碍层，不把同一历史点当作新证据叠加。
    for (int y = 0; y < spec.height; ++y) {
        for (int x = 0; x < spec.width; ++x) {
            const auto index = static_cast<std::size_t>(y) * spec.width + x;
            auto state = known_ ? (*known_)[index] : Occupancy::Unknown;
            if (obstacles_[index]) state = Occupancy::Occupied;
            if (map_.at({x, y}) != state) map_.set({x, y}, state);
        }
    }
}

bool StepSearch::canCacheSnapshot(std::int64_t stamp_ns) const {
    return (phase_ == StepPhase::StoppingAfterScan || phase_ == StepPhase::WaitingForSnapshot) &&
        stamp_ns >= scan_finished_ns_ && (!last_snapshot_ns_ || stamp_ns > *last_snapshot_ns_);
}

bool StepSearch::acceptSnapshot(std::int64_t stamp_ns, std::vector<bool> occupied, TimedPose pose) {
    if (phase_ != StepPhase::WaitingForSnapshot || !canCacheSnapshot(stamp_ns) ||
        occupied.size() != cellCount(map_)) return false;
    obstacles_ = std::move(occupied);
    last_snapshot_ns_ = stamp_ns;
    ++snapshot_count_;
    rebuildMap();
    mission_.recordObservation(pose.pose);
    phase_ = known_ ? StepPhase::Planning : StepPhase::WaitingForFreeMap;
    return true;
}

bool StepSearch::setTarget(Point3 point, double elapsed) {
    // 目标中心直接投影到 XY，障碍层的高度切片不用于筛选识别结果。
    if (terminal() || !std::isfinite(elapsed) || !std::isfinite(point.z) ||
        !mission_.setTarget({point.x, point.y})) return false;
    if (phase_ == StepPhase::Following) changePhase(StepPhase::StoppingForTarget, elapsed);
    return true;
}

Velocity StepSearch::tick(double elapsed, std::optional<TimedPose> pose) {
    if (terminal() || !std::isfinite(elapsed)) return {};
    if (!pose) {
        if (phase_ != StepPhase::WaitingForPose) {
            mission_.tick(elapsed, std::nullopt);
            changePhase(StepPhase::WaitingForPose, elapsed);
        }
        return {};
    }

    switch (phase_) {
        case StepPhase::WaitingForPose:
            changePhase(StepPhase::StoppingBeforeScan, elapsed);
            return {};
        case StepPhase::StoppingBeforeScan:
            if (elapsed - phase_start_ < config_.settle_seconds) return {};
            last_yaw_ = pose->pose.yaw;
            scan_progress_ = 0.0;
            changePhase(StepPhase::Scanning, elapsed);
            return {0.0, config_.scan_angular};
        case StepPhase::Scanning:
            // 角度以连续位姿为准，跨越 ±π 时取最短带符号的角度差。
            scan_progress_ += std::remainder(pose->pose.yaw - last_yaw_, two_pi);
            last_yaw_ = pose->pose.yaw;
            if (scan_progress_ >= two_pi - 0.03) {
                scan_finished_ns_ = pose->stamp_ns;
                changePhase(StepPhase::StoppingAfterScan, elapsed);
            } else if (elapsed - phase_start_ >= config_.observation_timeout) {
                changePhase(StepPhase::ScanTimeout, elapsed);
            } else {
                return {0.0, config_.scan_angular};
            }
            return {};
        case StepPhase::StoppingAfterScan:
            if (elapsed - phase_start_ >= config_.settle_seconds) {
                changePhase(StepPhase::WaitingForSnapshot, elapsed);
            }
            return {};
        case StepPhase::WaitingForSnapshot:
            if (elapsed - phase_start_ >= config_.snapshot_timeout) {
                changePhase(StepPhase::SnapshotTimeout, elapsed);
            }
            return {};
        case StepPhase::WaitingForFreeMap:
            if (known_) {
                rebuildMap();
                phase_ = StepPhase::Planning;
            }
            return {};
        case StepPhase::StoppingForTarget:
            if (elapsed - phase_start_ >= config_.settle_seconds) {
                changePhase(StepPhase::Planning, elapsed);
            }
            return {};
        case StepPhase::Planning:
        case StepPhase::Following: {
            const auto command = mission_.tick(elapsed, pose->pose);
            switch (mission_.state()) {
                case State::Exploring:
                case State::ApproachingTarget:
                    phase_ = StepPhase::Following;
                    return command;
                case State::Scanning:
                    changePhase(StepPhase::StoppingBeforeScan, elapsed);
                    return {};
                case State::Arrived:
                    phase_ = StepPhase::Arrived;
                    return {};
                case State::NotFound:
                    phase_ = StepPhase::Finished;
                    return {};
                case State::TargetUnreachable:
                    phase_ = StepPhase::TargetUnreachable;
                    return {};
                default:
                    phase_ = StepPhase::Blocked;
                    return {};
            }
        }
        default:
            return {};
    }
}

}  // namespace slamcar
