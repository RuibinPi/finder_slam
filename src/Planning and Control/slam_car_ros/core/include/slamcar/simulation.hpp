#pragma once

#include "slamcar/navigation.hpp"

#include <array>

namespace slamcar {

// 串口和软件演示共用同一场景、传感器模型和规划逻辑。
inline constexpr GridSpec demoGrid{44, 30, 0.12, {0.0, 0.0}};
inline constexpr Cell demoTarget{31, 16};
inline constexpr Cell demoStart{9, 13};
inline constexpr double demoRange = 1.95;

OccupancyGrid makeArena(GridSpec spec, bool has_target, Cell target);
std::vector<Point3> syntheticScan(const OccupancyGrid& arena, Pose2 pose, double range);
bool cameraSees(const OccupancyGrid& arena, Pose2 pose, Cell target);
Pose2 advancePose(Pose2 pose, Velocity speed, double elapsed);

using WheelSpeeds = std::array<double, 4>;

// 轮速是编码器测出的线速度。左右各取两轮均值，再由有效轮距换算角速度。
Velocity velocityFromWheels(const WheelSpeeds& wheels, double track_width);

class HilSimulation {
public:
    explicit HilSimulation(double track_width);
    void observeWheels(const WheelSpeeds& wheels, double now);
    Velocity tick(double now);
    bool hasFreshFeedback(double now) const;

    const OccupancyGrid& map() const { return map_; }
    const Mission& mission() const { return mission_; }
    Pose2 pose() const { return pose_; }
    Point2 scanOrigin() const { return scan_origin_; }
    const std::vector<Point3>& scan() const { return scan_; }
    const std::vector<Point2>& trail() const { return trail_; }
    bool collided() const { return collided_; }

private:
    double track_width_;
    OccupancyGrid arena_;
    OccupancyGrid map_;
    CostGrid truth_;
    Mission mission_;
    Pose2 pose_;
    Point2 scan_origin_;
    std::vector<Point3> scan_;
    std::vector<Point2> trail_;
    std::optional<double> last_feedback_;
    std::optional<double> last_scan_;
    Velocity last_velocity_;
    bool collided_{};
};

// 用可控的延迟模拟电机响应，供无硬件预演和自动测试共用。
WheelSpeeds simulatedWheelFeedback(WheelSpeeds previous, Velocity command,
                                   double track_width, double elapsed);
int runHilSelfTest();

}  // namespace slamcar
