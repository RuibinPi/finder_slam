#include "ros_display.hpp"
#include "slamcar/simulation.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Pose = geometry_msgs::msg::PoseStamped;
using Cloud = sensor_msgs::msg::PointCloud2;
using Twist = geometry_msgs::msg::Twist;

constexpr double track_width = 0.20;
constexpr double sensor_height = 0.24;
constexpr slamcar::GridSpec mock_room{
    slamcar::demoGrid.width, slamcar::demoGrid.height, slamcar::demoGrid.resolution,
    {-2.64, -1.80}
};

class MockDmvioNode : public rclcpp::Node {
public:
    MockDmvioNode() : Node("mock_dmvio"),
        world_frame_(declare_parameter<std::string>("world_frame", "dmvio_world")),
        max_range_(declare_parameter("max_range", 4.0)) {
        if (world_frame_.empty() || !std::isfinite(max_range_) || max_range_ <= 0.0) {
            throw std::invalid_argument("world_frame must be set and max_range must be positive");
        }
        const auto pose_topic = declare_parameter<std::string>("pose_topic", "/metric_pose");
        const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/dmvio/map_points");
        pose_pub_ = create_publisher<Pose>(pose_topic, rclcpp::SensorDataQoS());
        cloud_pub_ = create_publisher<Cloud>(cloud_topic, rclcpp::SensorDataQoS());
        command_sub_ = create_subscription<Twist>("/slam_car_live/cmd_vel_preview", rclcpp::QoS(1),
            [this](Twist::ConstSharedPtr message) {
                const auto linear = message->linear.x;
                const auto angular = message->angular.z;
                if (!std::isfinite(linear) || !std::isfinite(angular)) {
                    command_time_.reset();
                    return;
                }
                command_ = {std::clamp(linear, -0.30, 0.30), std::clamp(angular, -1.0, 1.0)};
                command_time_ = Clock::now();
            });
        timer_ = create_wall_timer(40ms, [this] { tick(); });
        RCLCPP_INFO(get_logger(), "Simulated input publishers: %s and %s",
                    pose_topic.c_str(), cloud_topic.c_str());
    }

private:
    void tick() {
        const auto current = Clock::now();
        const double elapsed = std::min(0.08, std::chrono::duration<double>(current - last_tick_).count());
        last_tick_ = current;
        const auto requested = command_time_ && current - *command_time_ <= 350ms
            ? command_ : slamcar::Velocity{};

        // 使用同一套模拟轮速和运动模型，反馈只更新这个虚拟房间里的车。
        const auto previous_speed = slamcar::velocityFromWheels(wheels_, track_width);
        wheels_ = slamcar::simulatedWheelFeedback(wheels_, requested, track_width, elapsed);
        const auto speed = slamcar::velocityFromWheels(wheels_, track_width);
        const slamcar::Velocity average{(previous_speed.linear + speed.linear) / 2,
                                      (previous_speed.angular + speed.angular) / 2};
        const auto next = slamcar::advancePose(pose_, average, elapsed);
        const auto from = arena_.cellAt(pose_.position);
        const auto to = arena_.cellAt(next.position);
        if (from && to && truth_.canStep(*from, *to)) {
            pose_ = next;
        } else {
            // 虚拟墙挡住平移时，保留原地调整方向的能力。
            pose_.yaw = next.yaw;
            wheels_ = {};
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Simulated translation blocked by the room");
        }

        std_msgs::msg::Header header;
        header.frame_id = world_frame_;
        header.stamp = now();
        auto pose = slam_car_ros::asPose(header, pose_.position, pose_.yaw);
        pose.pose.position.z = sensor_height;
        pose_pub_->publish(pose);
        // 位姿约 25 Hz，点云约 5 Hz。每次扫描都使用同一时刻的位姿和时间戳。
        if (step_++ % 5 == 0) publishCloud(header);
    }

    void publishCloud(const std_msgs::msg::Header& header) {
        const auto returns = slamcar::syntheticScan(arena_, pose_, max_range_);
        Cloud cloud;
        cloud.header = header;
        cloud.height = 1;
        cloud.is_dense = true;
        const std::uint16_t one = 1;
        cloud.is_bigendian = *reinterpret_cast<const unsigned char*>(&one) == 0;
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(returns.size());
        sensor_msgs::PointCloud2Iterator<float> coordinates(cloud, "x");
        for (const auto& point : returns) {
            coordinates[0] = static_cast<float>(point.x);
            coordinates[1] = static_cast<float>(point.y);
            coordinates[2] = static_cast<float>(point.z);
            ++coordinates;
        }
        cloud_pub_->publish(cloud);
    }

    std::string world_frame_;
    double max_range_;
    slamcar::OccupancyGrid arena_{slamcar::makeArena(mock_room, false, slamcar::demoTarget)};
    slamcar::CostGrid truth_{arena_, slamcar::NavigationConfig{}.robot_clearance};
    slamcar::Pose2 pose_{arena_.center(slamcar::demoStart), 0.0};
    slamcar::WheelSpeeds wheels_{};
    slamcar::Velocity command_{};
    std::optional<Clock::time_point> command_time_;
    Clock::time_point last_tick_{Clock::now()};
    std::uint64_t step_{};
    rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
    rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
    rclcpp::Subscription<Twist>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MockDmvioNode>());
    rclcpp::shutdown();
    return 0;
}
