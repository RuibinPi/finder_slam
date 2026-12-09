#include "slamcar/simulation.hpp"
#include "ros_display.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace {

using namespace std::chrono_literals;
using slamcar::State;
using slam_car_ros::asGrid;
using slam_car_ros::asPlan;
using slam_car_ros::asPose;
using slam_car_ros::asTrail;

constexpr auto period = 40ms;
constexpr double step_seconds = std::chrono::duration<double>(period).count();
constexpr double track_width = 0.20;

class SearchSimNode : public rclcpp::Node {
public:
    SearchSimNode() : Node("slam_car_sim") {
        // 保留最近的可视化消息，RViz 晚启动也能看到地图和当前轨迹。
        const auto display_qos = rclcpp::QoS(1).transient_local();
        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("~/map", display_qos);
        path_pub_ = create_publisher<nav_msgs::msg::Path>("~/plan", display_qos);
        trail_pub_ = create_publisher<nav_msgs::msg::Path>("~/trail", display_qos);
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", display_qos);
        target_pub_ = create_publisher<visualization_msgs::msg::Marker>("~/target", display_qos);
        state_pub_ = create_publisher<std_msgs::msg::String>("~/state", display_qos);
        // 私有话题默认解析为 /slam_car_sim/cmd_vel，底盘桥订阅的 /cmd_vel 不会收到。
        velocity_pub_ = create_publisher<geometry_msgs::msg::Twist>("~/cmd_vel", rclcpp::QoS(1));
        timer_ = create_wall_timer(period, [this] { step(); });
    }

private:
    void step() {
        if (!finished_) {
            // 固定步长与原来的软件闭环自测一致。ROS 时间只用于标记发布消息。
            const double time = static_cast<double>(step_count_++) * step_seconds;
            wheels_ = slamcar::simulatedWheelFeedback(wheels_, command_, track_width, step_seconds);
            simulation_.observeWheels(wheels_, time);
            command_ = simulation_.tick(time);

            const auto state = simulation_.mission().state();
            const bool collision = simulation_.collided();
            finished_ = collision || state == State::Arrived ||
                        state == State::NotFound || state == State::TargetUnreachable;
            if (finished_) command_ = {};

            const std::string phase = collision ? "virtual_collision" : slamcar::stateName(state);
            if (phase != last_phase_) {
                std_msgs::msg::String message;
                message.data = phase;
                state_pub_->publish(message);
                RCLCPP_INFO(get_logger(), "Simulation %.2f s: %s", time, phase.c_str());
                last_phase_ = phase;
            }

            std_msgs::msg::Header header;
            header.frame_id = "map";
            header.stamp = this->now();
            const auto pose = simulation_.pose();
            pose_pub_->publish(asPose(header, pose.position, pose.yaw));
            if (step_count_ % 5 == 1 || finished_) {
                publishMap(header);
                publishPaths(header);
                publishTarget(header);
            }
        }

        // 结束后也持续发布零速，方便终端核对停止状态。
        geometry_msgs::msg::Twist velocity;
        velocity.linear.x = command_.linear;
        velocity.angular.z = command_.angular;
        velocity_pub_->publish(velocity);
    }

    void publishMap(const std_msgs::msg::Header& header) {
        const auto& map = simulation_.map();
        if (published_revision_ == map.revision()) return;

        map_pub_->publish(asGrid(header, map));
        published_revision_ = map.revision();
    }

    void publishPaths(const std_msgs::msg::Header& header) {
        path_pub_->publish(asPlan(header, simulation_.map(), simulation_.mission().path()));
        trail_pub_->publish(asTrail(header, simulation_.trail()));
    }

    void publishTarget(const std_msgs::msg::Header& header) {
        using Marker = visualization_msgs::msg::Marker;
        Marker marker;
        marker.header = header;
        marker.ns = "confirmed_target";
        marker.type = Marker::SPHERE;
        marker.pose.orientation.w = 1.0;
        marker.action = Marker::DELETE;
        if (const auto target = simulation_.mission().target()) {
            marker.action = Marker::ADD;
            marker.pose.position.x = target->x;
            marker.pose.position.y = target->y;
            marker.pose.position.z = 0.10;
            marker.scale.x = marker.scale.y = marker.scale.z = 0.16;
            marker.color.r = 1.0F;
            marker.color.g = 0.45F;
            marker.color.a = 1.0F;
        }
        target_pub_->publish(marker);
    }

    slamcar::HilSimulation simulation_{track_width};
    slamcar::WheelSpeeds wheels_{};
    slamcar::Velocity command_{};
    std::uint64_t step_count_{};
    std::optional<std::size_t> published_revision_;
    std::string last_phase_;
    bool finished_{};
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_, trail_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr target_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchSimNode>());
    rclcpp::shutdown();
    return 0;
}
