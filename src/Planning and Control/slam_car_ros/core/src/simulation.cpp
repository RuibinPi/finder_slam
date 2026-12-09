#include "slamcar/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace slamcar {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double feedbackTimeout = 0.35;
constexpr auto hilNavigation = [] {
    // 二维演示的台架速度上限，降低接近拐点时的前进速度。
    NavigationConfig config;
    config.max_linear = 0.14;
    return config;
}();

}  // namespace

// 完整场景仅用于生成模拟传感器输入和做碰撞检查，规划器从未知地图开始。
OccupancyGrid makeArena(GridSpec spec, bool has_target, Cell target) {
    OccupancyGrid arena(spec);
    for (int y = 0; y < spec.height; ++y) {
        for (int x = 0; x < spec.width; ++x) {
            const bool boundary = x == 0 || y == 0 || x == spec.width - 1 || y == spec.height - 1;
            const bool partition = x == 22 && !(y >= 17 && y <= 24);
            const bool crate = x >= 29 && x <= 31 && y >= 15 && y <= 17;
            arena.set({x, y}, boundary || partition || crate ? Occupancy::Occupied : Occupancy::Free);
        }
    }
    if (has_target) arena.set(target, Occupancy::Occupied);
    return arena;
}

std::vector<Point3> syntheticScan(const OccupancyGrid& arena, Pose2 pose, double range) {
    // 固定高度模拟一圈激光。无回波时给出超量程端点，由建图器截回有效观测范围。
    constexpr int beams = 240;
    std::vector<Point3> points;
    points.reserve(beams);
    for (int i = 0; i < beams; ++i) {
        const double angle = i * (2 * pi / beams);
        const Point2 direction{std::cos(angle), std::sin(angle)};
        double length = 0.02;
        for (; length <= range; length += 0.024) {
            const auto cell = arena.cellAt({pose.position.x + length * direction.x,
                                            pose.position.y + length * direction.y});
            if (!cell || arena.at(*cell) == Occupancy::Occupied) break;
        }
        points.push_back({pose.position.x + length * direction.x,
                          pose.position.y + length * direction.y, 0.24});
    }
    return points;
}

bool cameraSees(const OccupancyGrid& arena, Pose2 pose, Cell target) {
    // 简化的视觉检测要求目标在车头视场和量程内，并且视线无遮挡。
    const Point2 point = arena.center(target);
    const double dx = point.x - pose.position.x, dy = point.y - pose.position.y;
    const double range = std::hypot(dx, dy);
    const double direction = std::atan2(dy, dx);
    if (range > 1.55 || std::abs(std::remainder(direction - pose.yaw, 2 * pi)) > 0.47) return false;
    for (double length = 0.025; length < range; length += 0.025) {
        const auto cell = arena.cellAt({pose.position.x + length * dx / range,
                                        pose.position.y + length * dy / range});
        if (!cell) return false;
        if (*cell == target) return true;
        if (arena.at(*cell) != Occupancy::Free) return false;
    }
    return true;
}

Pose2 advancePose(Pose2 pose, Velocity speed, double elapsed) {
    pose.position.x += elapsed * speed.linear * std::cos(pose.yaw + elapsed * speed.angular / 2);
    pose.position.y += elapsed * speed.linear * std::sin(pose.yaw + elapsed * speed.angular / 2);
    pose.yaw = std::remainder(pose.yaw + elapsed * speed.angular, 2 * pi);
    return pose;
}

Velocity velocityFromWheels(const WheelSpeeds& wheels, double track_width) {
    const double left = (wheels[0] + wheels[1]) * 0.5;
    const double right = (wheels[2] + wheels[3]) * 0.5;
    return {(left + right) * 0.5, (right - left) / track_width};
}

HilSimulation::HilSimulation(double track_width)
    : track_width_(track_width), arena_(makeArena(demoGrid, true, demoTarget)), map_(demoGrid),
      truth_(arena_, hilNavigation.robot_clearance), mission_(map_, hilNavigation),
      pose_{map_.center(demoStart), 0.0}, scan_origin_(pose_.position), trail_{pose_.position} {
    if (!std::isfinite(track_width_) || track_width_ <= 0) {
        throw std::invalid_argument("Wheel track must be positive and finite");
    }
}

bool HilSimulation::hasFreshFeedback(double now) const {
    return last_feedback_ && now >= *last_feedback_ && now - *last_feedback_ <= feedbackTimeout;
}

void HilSimulation::observeWheels(const WheelSpeeds& wheels, double now) {
    if (!std::isfinite(now) || (last_feedback_ && now <= *last_feedback_) ||
        !std::all_of(wheels.begin(), wheels.end(), [](double speed) {
            return std::isfinite(speed) && std::abs(speed) <= 2.0;
        })) return;
    const auto speed = velocityFromWheels(wheels, track_width_);
    if (!collided_ && hasFreshFeedback(now)) {
        const double elapsed = now - *last_feedback_;
        const Velocity average{(last_velocity_.linear + speed.linear) * 0.5,
                               (last_velocity_.angular + speed.angular) * 0.5};
        const auto previous = map_.cellAt(pose_.position);
        // 图上的位移只来自编码器。已有样本和当前样本的均值用于积分，掉线间隔不补算。
        pose_ = advancePose(pose_, average, elapsed);
        const auto current = map_.cellAt(pose_.position);
        collided_ = !previous || !current || !truth_.canStep(*previous, *current);
        if (std::hypot(pose_.position.x - trail_.back().x, pose_.position.y - trail_.back().y) >= 0.015) {
            trail_.push_back(pose_.position);
        }
    }
    last_feedback_ = now;
    last_velocity_ = speed;
}

Velocity HilSimulation::tick(double now) {
    if (collided_ || !std::isfinite(now)) return {};
    std::optional<Detection> detection;
    if (!last_scan_ || now - *last_scan_ >= 0.20) {
        scan_origin_ = pose_.position;
        scan_ = syntheticScan(arena_, pose_, demoRange);
        MappingConfig mapping;
        mapping.max_range = demoRange;
        map_.integrateScan({scan_origin_.x, scan_origin_.y, 0.24}, scan_, mapping);
        if (cameraSees(arena_, pose_, demoTarget)) {
            detection = Detection{map_.center(demoTarget), 0.92, now};
        }
        last_scan_ = now;
    }
    return mission_.tick(now, hasFreshFeedback(now) ? std::optional<Pose2>(pose_) : std::nullopt, detection);
}

WheelSpeeds simulatedWheelFeedback(WheelSpeeds previous, Velocity command, double track_width, double elapsed) {
    const double turn = command.angular * track_width * 0.5;
    const WheelSpeeds target{{command.linear - turn, command.linear - turn,
                              command.linear + turn, command.linear + turn}};
    const double blend = 1.0 - std::exp(-elapsed / 0.075);
    for (std::size_t i = 0; i < previous.size(); ++i) previous[i] += (target[i] - previous[i]) * blend;
    return previous;
}

int runHilSelfTest() {
    constexpr double track = 0.20;
    HilSimulation disconnected(track);
    const auto initial = disconnected.pose();
    if (disconnected.tick(0).linear != 0.0 || disconnected.hasFreshFeedback(0)) return 1;
    disconnected.observeWheels({}, 0);
    disconnected.tick(0.01);
    disconnected.observeWheels({}, 0.1);
    if (disconnected.pose().position.x != initial.position.x || disconnected.hasFreshFeedback(0.5) ||
        disconnected.tick(0.5).angular != 0.0) return 1;
    const auto forward = velocityFromWheels({0.1, 0.1, 0.1, 0.1}, track);
    const auto left_turn = velocityFromWheels({-0.1, -0.1, 0.1, 0.1}, track);
    if (std::abs(forward.linear - 0.1) > 1e-9 || forward.angular != 0 ||
        left_turn.linear != 0 || std::abs(left_turn.angular - 1.0) > 1e-9) return 1;

    HilSimulation sim(track);
    WheelSpeeds wheels{};
    Velocity command{};
    constexpr double dt = 0.04;
    for (int i = 0; i < 4000; ++i) {
        const double time = i * dt;
        wheels = simulatedWheelFeedback(wheels, command, track, dt);
        sim.observeWheels(wheels, time);
        command = sim.tick(time);
        if (sim.collided()) {
            std::cerr << "HIL test stopped on a virtual obstacle at " << time << " s\n";
            return 1;
        }
        if (sim.mission().state() == State::Arrived) {
            std::cout << "HIL simulated encoder loop arrived at " << time << " s; trail points "
                      << sim.trail().size() << '\n';
            return command.linear == 0 && command.angular == 0 && sim.trail().size() > 10 ? 0 : 1;
        }
    }
    std::cerr << "HIL encoder loop did not reach the target\n";
    return 1;
}

}  // namespace slamcar
