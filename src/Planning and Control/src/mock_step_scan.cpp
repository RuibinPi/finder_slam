#include "ros_display.hpp"
#include "slamcar/simulation.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Pose = geometry_msgs::msg::PoseStamped;
using Cloud = sensor_msgs::msg::PointCloud2;
using Grid = nav_msgs::msg::OccupancyGrid;
using Twist = geometry_msgs::msg::Twist;

constexpr double track_width = 0.20;
constexpr slamcar::GridSpec room{44, 30, 0.12, {-2.64, -1.80}};
constexpr slamcar::GridSpec reference_grid{200, 200, 0.05, {-5.0, -5.0}};

class MockStepScanNode : public rclcpp::Node {
public:
    MockStepScanNode() : Node("mock_step_scan") {
        pose_pub_ = create_publisher<Pose>("/slam_car_step_scan/mock/pose", rclcpp::SensorDataQoS());
        cloud_pub_ = create_publisher<Cloud>("/slam_car_step_scan/mock/points", rclcpp::SensorDataQoS());
        known_pub_ = create_publisher<Grid>("/slam_car_step_scan/mock/free_map", rclcpp::QoS(1).transient_local());
        velocity_sub_ = create_subscription<Twist>("/slam_car_step_scan/cmd_vel_preview", rclcpp::QoS(1),
            [this](Twist::ConstSharedPtr message) {
                if (!std::isfinite(message->linear.x) || !std::isfinite(message->angular.z)) return;
                command_ = {std::clamp(message->linear.x, -0.25, 0.25),
                            std::clamp(message->angular.z, -0.9, 0.9)};
                command_time_ = Clock::now();
            });
        timer_ = create_wall_timer(40ms, [this] { tick(); });
    }

private:
    void tick() {
        const auto current = Clock::now();
        const double elapsed = std::min(0.08, std::chrono::duration<double>(current - last_tick_).count());
        last_tick_ = current;
        const auto requested = command_time_ && current - *command_time_ <= 350ms
            ? command_ : slamcar::Velocity{};
        const auto before = slamcar::velocityFromWheels(wheels_, track_width);
        wheels_ = slamcar::simulatedWheelFeedback(wheels_, requested, track_width, elapsed);
        const auto after = slamcar::velocityFromWheels(wheels_, track_width);
        const slamcar::Velocity average{(before.linear + after.linear) / 2,
                                       (before.angular + after.angular) / 2};
        const auto next = slamcar::advancePose(pose_, average, elapsed);
        const auto a = arena_.cellAt(pose_.position);
        const auto b = arena_.cellAt(next.position);
        if (a && b && truth_.canStep(*a, *b)) pose_ = next;
        else {
            pose_.yaw = next.yaw;
            wheels_ = {};
        }
        std_msgs::msg::Header header;
        header.frame_id = "dmvio_world";
        header.stamp = now();
        pose_pub_->publish(slam_car_ros::asPose(header, pose_.position, pose_.yaw));
        if (step_++ % 5 == 0) publishSnapshot(header);
    }

    void publishSnapshot(const std_msgs::msg::Header& header) {
        constexpr double range = slamcar::demoRange;
        auto points = slamcar::syntheticScan(arena_, pose_, range);
        for (auto& point : points) {
            point.z = 0.0;
            const auto cell = arena_.cellAt({point.x, point.y});
            if (!cell || arena_.at(*cell) != slamcar::Occupancy::Occupied ||
                std::hypot(point.x - pose_.position.x, point.y - pose_.position.y) > range) continue;
            constexpr double voxel = 0.025;
            const auto key = std::make_pair(static_cast<int>(std::floor(point.x / voxel)),
                                            static_cast<int>(std::floor(point.y / voxel)));
            if (seen_.insert(key).second) history_.push_back(point);
        }

        // 模拟传感器另外提供已观测空地，真实分段节点仍然只投影累计点云。
        known_.integrateScan({pose_.position.x, pose_.position.y, 0.0}, points, {-0.1, 0.1, range});
        auto free_map = slam_car_ros::asGrid(header, known_);
        for (auto& cell : free_map.data) if (cell != 0) cell = -1;
        known_pub_->publish(free_map);
        if (history_.empty()) return;

        Cloud snapshot;
        snapshot.header = header;
        snapshot.height = 1;
        snapshot.is_dense = true;
        const std::uint16_t one = 1;
        snapshot.is_bigendian = *reinterpret_cast<const unsigned char*>(&one) == 0;
        sensor_msgs::PointCloud2Modifier modifier(snapshot);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(history_.size());
        sensor_msgs::PointCloud2Iterator<float> coordinate(snapshot, "x");
        for (const auto& point : history_) {
            coordinate[0] = static_cast<float>(point.x);
            coordinate[1] = static_cast<float>(point.y);
            coordinate[2] = static_cast<float>(point.z);
            ++coordinate;
        }
        cloud_pub_->publish(snapshot);
    }

    slamcar::OccupancyGrid arena_{slamcar::makeArena(room, false, slamcar::demoTarget)};
    slamcar::CostGrid truth_{arena_, slamcar::NavigationConfig{}.robot_clearance};
    slamcar::OccupancyGrid known_{reference_grid};
    slamcar::Pose2 pose_{arena_.center(slamcar::demoStart), 0.0};
    slamcar::WheelSpeeds wheels_{};
    slamcar::Velocity command_{};
    std::optional<Clock::time_point> command_time_;
    Clock::time_point last_tick_{Clock::now()};
    std::uint64_t step_{};
    std::set<std::pair<int,int>> seen_;
    std::vector<slamcar::Point3> history_;
    rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
    rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
    rclcpp::Publisher<Grid>::SharedPtr known_pub_;
    rclcpp::Subscription<Twist>::SharedPtr velocity_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MockStepScanNode>());
    rclcpp::shutdown();
    return 0;
}
