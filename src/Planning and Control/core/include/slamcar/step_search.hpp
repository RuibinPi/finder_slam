#pragma once

#include "slamcar/navigation.hpp"

namespace slamcar {

// 新版 ROS 节点与纯 C++ 测试共用此状态机。
enum class StepPhase {
    WaitingForPose, StoppingBeforeScan, Scanning, StoppingAfterScan,
    WaitingForSnapshot, WaitingForFreeMap, Planning, Following, StoppingForTarget,
    Arrived, Finished, TargetUnreachable, Blocked, ScanTimeout, SnapshotTimeout
};

const char* stepPhaseName(StepPhase phase);

struct TimedPose {
    Pose2 pose;
    std::int64_t stamp_ns;
};

struct StepConfig {
    double max_linear{0.14};
    double scan_angular{0.55};
    double robot_clearance{0.15};
    double settle_seconds{0.35};
    double observation_timeout{25.0};
    double snapshot_timeout{6.0};
};

class StepSearch {
public:
    explicit StepSearch(GridSpec spec, StepConfig config = {});

    Velocity tick(double elapsed, std::optional<TimedPose> pose);
    void setKnownMap(std::vector<Occupancy> cells);
    bool acceptSnapshot(std::int64_t stamp_ns, std::vector<bool> occupied, TimedPose pose);
    bool canCacheSnapshot(std::int64_t stamp_ns) const;
    bool setTarget(Point3 point, double elapsed);
    std::optional<Point2> target() const { return mission_.target(); }

    StepPhase phase() const { return phase_; }
    bool terminal() const;
    const OccupancyGrid& map() const { return map_; }
    const std::vector<Cell>& path() const;
    std::size_t snapshotCount() const { return snapshot_count_; }

private:
    void rebuildMap();
    void changePhase(StepPhase phase, double elapsed);

    StepConfig config_;
    OccupancyGrid map_;
    Mission mission_;
    std::optional<std::vector<Occupancy>> known_;
    std::vector<bool> obstacles_;
    StepPhase phase_{StepPhase::WaitingForPose};
    double phase_start_{};
    double last_yaw_{};
    double scan_progress_{};
    std::int64_t scan_finished_ns_{};
    std::optional<std::int64_t> last_snapshot_ns_;
    std::size_t snapshot_count_{};
};

}  // namespace slamcar
