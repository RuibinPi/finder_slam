#include "cloud_xyz.hpp"
#include "ros_display.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Transform.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

using namespace std::chrono_literals;
using slam_car_ros::asGrid;
using slam_car_ros::asPlan;
using slam_car_ros::asPose;
using slam_car_ros::asTrail;
using slam_car_ros::CloudXYZ;
using PoseMessage = geometry_msgs::msg::PoseStamped;
using Cloud = sensor_msgs::msg::PointCloud2;
using SteadyClock = std::chrono::steady_clock;
using Stamp = std::int64_t;

constexpr Stamp second = 1'000'000'000;
constexpr Stamp max_pose_gap = 250'000'000;
constexpr Stamp pose_timeout = 350'000'000;
constexpr Stamp cloud_timeout = second;
constexpr double half_height = 0.10;

struct PoseSample {
    Stamp time;
    tf2::Transform world_from_sensor;

    slamcar::Pose2 planar() const {
        double roll, pitch, yaw;
        world_from_sensor.getBasis().getRPY(roll, pitch, yaw);
        const auto& position = world_from_sensor.getOrigin();
        return {{position.x(), position.y()}, yaw};
    }
};

struct PendingCloud {
    Stamp time;
    SteadyClock::time_point received;
    Cloud::ConstSharedPtr cloud;
};

std::optional<Stamp> stampOf(const std_msgs::msg::Header& header) {
    if (header.stamp.sec < 0 || header.stamp.nanosec >= second) return std::nullopt;
    return Stamp{header.stamp.sec} * second + header.stamp.nanosec;
}

bool fresh(Stamp now, Stamp stamp, Stamp timeout) {
    return now >= stamp && now - stamp <= timeout;
}

class SearchLiveNode : public rclcpp::Node {
public:
    SearchLiveNode() : Node("slam_car_live"),
        world_frame_(declare_parameter<std::string>("world_frame", "dmvio_world")),
        sensor_frame_(declare_parameter<std::string>("sensor_frame", "")),
        max_range_(declare_parameter("max_range", 4.0)),
        map_(slamcar::GridSpec{200, 200, declare_parameter("resolution", 0.05),
                             {declare_parameter("origin_x", -5.0), declare_parameter("origin_y", -5.0)}}),
        mission_(map_, [this] {
            slamcar::NavigationConfig config;
            config.max_linear = declare_parameter("max_linear", 0.14);
            return config;
        }()) {
        if (world_frame_.empty() || !std::isfinite(max_range_) || max_range_ <= 0.0) {
            throw std::invalid_argument("world_frame must be set and max_range must be positive");
        }

        const auto display_qos = rclcpp::QoS(1).transient_local();
        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("~/map", display_qos);
        plan_pub_ = create_publisher<nav_msgs::msg::Path>("~/plan", display_qos);
        trail_pub_ = create_publisher<nav_msgs::msg::Path>("~/trail", display_qos);
        pose_pub_ = create_publisher<PoseMessage>("~/pose", display_qos);
        state_pub_ = create_publisher<std_msgs::msg::String>("~/state", display_qos);
        velocity_pub_ = create_publisher<geometry_msgs::msg::Twist>("~/cmd_vel_preview", rclcpp::QoS(1));

        const auto pose_topic = declare_parameter<std::string>("pose_topic", "/metric_pose");
        const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/dmvio/map_points");
        pose_sub_ = create_subscription<PoseMessage>(pose_topic, rclcpp::SensorDataQoS(),
            [this](PoseMessage::ConstSharedPtr message) { receivePose(*message); });
        cloud_sub_ = create_subscription<Cloud>(cloud_topic, rclcpp::SensorDataQoS(),
            [this](Cloud::ConstSharedPtr message) { receiveCloud(std::move(message)); });
        timer_ = create_wall_timer(100ms, [this] { tick(); });
        RCLCPP_INFO(get_logger(), "Pose: %s, cloud: %s, fixed frame: %s",
                    pose_topic.c_str(), cloud_topic.c_str(), world_frame_.c_str());
    }

private:
    void receivePose(const PoseMessage& message) {
        if (message.header.frame_id != world_frame_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Pose frame '%s' does not match world_frame '%s'",
                message.header.frame_id.c_str(), world_frame_.c_str());
            return;
        }
        const auto stamp = stampOf(message.header);
        const auto& p = message.pose.position;
        const auto& q = message.pose.orientation;
        tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
        if (!stamp || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(rotation.length2()) || rotation.length2() < 1e-12) return;

        const auto at = std::lower_bound(poses_.begin(), poses_.end(), *stamp,
            [](const PoseSample& pose, Stamp value) { return pose.time < value; });
        if (at != poses_.end() && at->time == *stamp) return;
        poses_.insert(at, {*stamp, tf2::Transform(rotation.normalized(), tf2::Vector3(p.x, p.y, p.z))});
        // 保留最近约两秒的位姿，并限制高频输入时的内存占用。
        while (poses_.size() > 300 || poses_.back().time - poses_.front().time > 2 * second) {
            poses_.pop_front();
        }
    }

    void receiveCloud(Cloud::ConstSharedPtr cloud) {
        const auto& frame = cloud->header.frame_id;
        if (frame != world_frame_ && (sensor_frame_.empty() || frame != sensor_frame_)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Unexpected cloud frame '%s'; set sensor_frame for a local scan aligned with the pose",
                frame.c_str());
            return;
        }
        const auto time = stampOf(cloud->header);
        if (!time || cloud->width == 0 || cloud->height == 0 ||
            (last_scan_time_ && *time <= *last_scan_time_)) return;
        const auto at = std::lower_bound(clouds_.begin(), clouds_.end(), *time,
            [](const PendingCloud& scan, Stamp value) { return scan.time < value; });
        if (at != clouds_.end() && at->time == *time) return;
        clouds_.insert(at, {*time, SteadyClock::now(), std::move(cloud)});
        if (clouds_.size() > 4) clouds_.pop_front();
    }

    std::optional<tf2::Transform> sensorAt(Stamp time) const {
        const auto after = std::lower_bound(poses_.begin(), poses_.end(), time,
            [](const PoseSample& pose, Stamp value) { return pose.time < value; });
        if (after == poses_.end()) return std::nullopt;
        if (after->time == time) return after->world_from_sensor;
        if (after == poses_.begin()) return std::nullopt;
        const auto& before = *std::prev(after);
        const auto span = after->time - before.time;
        if (span > max_pose_gap) return std::nullopt;

        // 拿扫描前后两条位姿插值。平移用线性插值，旋转用四元数球面插值。
        const double ratio = static_cast<double>(time - before.time) / static_cast<double>(span);
        return tf2::Transform(
            before.world_from_sensor.getRotation().slerp(after->world_from_sensor.getRotation(), ratio),
            before.world_from_sensor.getOrigin().lerp(after->world_from_sensor.getOrigin(), ratio));
    }

    bool integrate(const Cloud& cloud, const tf2::Transform& world_from_sensor) {
        const CloudXYZ xyz(cloud);
        const auto& center = world_from_sensor.getOrigin();
        const slamcar::Point3 origin{center.x(), center.y(), center.z()};
        const slamcar::MappingConfig mapping{origin.z - half_height, origin.z + half_height, max_range_};
        const bool already_world = cloud.header.frame_id == world_frame_;
        std::vector<slamcar::Point3> points;
        for (std::size_t row = 0; row < cloud.height; ++row) {
            const auto* start = cloud.data.data() + row * cloud.row_step;
            for (std::size_t col = 0; col < cloud.width; ++col) {
                auto point = xyz.point(start + col * cloud.point_step);
                if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
                if (!already_world) {
                    const auto in_world = world_from_sensor * tf2::Vector3(point.x, point.y, point.z);
                    point = {in_world.x(), in_world.y(), in_world.z()};
                }
                if (std::abs(point.z - origin.z) <= half_height) points.push_back(point);
            }
        }
        if (points.empty()) return false;
        map_.integrateScan(origin, points, mapping);
        return true;
    }

    void processScans(Stamp now) {
        const auto received_at = SteadyClock::now();
        while (!clouds_.empty()) {
            auto& pending = clouds_.front();
            const auto pose = sensorAt(pending.time);
            if (pose && fresh(now, pending.time, cloud_timeout)) {
                try {
                    if (integrate(*pending.cloud, *pose)) {
                        if (!last_scan_time_) {
                            RCLCPP_INFO(get_logger(), "Integrated first time-matched point cloud");
                        }
                        last_scan_time_ = pending.time;
                    }
                } catch (const std::invalid_argument& error) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
                }
            } else if (received_at - pending.received < 350ms) {
                // 给后到的位姿留出匹配时间，避免用其他时刻的车位来清除空地。
                break;
            } else {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                    "Dropping a cloud without a time-matched pose; verify stamps and use_sim_time");
            }
            clouds_.pop_front();
        }
    }

    void tick() {
        const auto now = this->now();
        processScans(now.nanoseconds());
        std_msgs::msg::Header header;
        header.frame_id = world_frame_;
        header.stamp = now;
        std::optional<slamcar::Pose2> pose;
        if (!poses_.empty() && fresh(now.nanoseconds(), poses_.back().time, pose_timeout)) {
            pose = poses_.back().planar();
            pose_pub_->publish(asPose(header, pose->position, pose->yaw));
            if (trail_.empty() || std::hypot(pose->position.x - trail_.back().x,
                                             pose->position.y - trail_.back().y) >= 0.02) {
                trail_.push_back(pose->position);
                if (trail_.size() > 1500) trail_.pop_front();
                trail_pub_->publish(asTrail(header, trail_));
            }
        }

        if (map_revision_ != map_.revision()) {
            map_pub_->publish(asGrid(header, map_));
            map_revision_ = map_.revision();
        }
        const bool scan_fresh = last_scan_time_ && fresh(now.nanoseconds(), *last_scan_time_, cloud_timeout);
        const auto command = mission_.tick(now.seconds(), scan_fresh ? pose : std::nullopt);
        const std::string phase = pose && !scan_fresh ? "waiting_for_point_cloud" : slamcar::stateName(mission_.state());
        if (phase != last_phase_) {
            std_msgs::msg::String state;
            state.data = phase;
            state_pub_->publish(state);
            RCLCPP_INFO(get_logger(), "Live preview: %s", phase.c_str());
            last_phase_ = phase;
        }
        plan_pub_->publish(asPlan(header, map_, mission_.path()));
        // 真实数据联调只发布速度预览。点云或定位过期时，Mission 输出零速。
        geometry_msgs::msg::Twist velocity;
        velocity.linear.x = command.linear;
        velocity.angular.z = command.angular;
        velocity_pub_->publish(velocity);
    }

    std::string world_frame_, sensor_frame_;
    double max_range_;
    slamcar::OccupancyGrid map_;
    slamcar::Mission mission_;
    std::deque<PoseSample> poses_;
    std::deque<PendingCloud> clouds_;
    std::deque<slamcar::Point2> trail_;
    std::optional<Stamp> last_scan_time_;
    std::optional<std::size_t> map_revision_;
    std::string last_phase_;
    rclcpp::Subscription<PoseMessage>::SharedPtr pose_sub_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_, trail_pub_;
    rclcpp::Publisher<PoseMessage>::SharedPtr pose_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchLiveNode>());
    rclcpp::shutdown();
    return 0;
}
