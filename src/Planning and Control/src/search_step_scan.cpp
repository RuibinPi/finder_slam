#include "cloud_xyz.hpp"
#include "known_map.hpp"
#include "ros_display.hpp"
#include "slamcar/step_projection.hpp"
#include "slamcar/step_search.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;
using rclcpp::QoS;
using slam_car_ros::asGrid;
using slam_car_ros::asPlan;
using slam_car_ros::asPose;
using slam_car_ros::asTrail;
using slamcar::StepPhase;
using Clock = std::chrono::steady_clock;
using Cloud = sensor_msgs::msg::PointCloud2;
using Pose = geometry_msgs::msg::PoseStamped;
using Target = geometry_msgs::msg::PointStamped;
using Grid = nav_msgs::msg::OccupancyGrid;
using Twist = geometry_msgs::msg::Twist;
using State = std_msgs::msg::String;
using Count = std_msgs::msg::UInt64;
using Stamp = std::int64_t;

std::optional<Stamp> stampOf(const std_msgs::msg::Header& header) {
    constexpr Stamp second = 1'000'000'000;
    if (header.stamp.sec < 0 || header.stamp.nanosec >= second) return std::nullopt;
    return Stamp{header.stamp.sec} * second + header.stamp.nanosec;
}

class SearchStepScanNode : public rclcpp::Node {
public:
    SearchStepScanNode() : Node("slam_car_step_scan"),
        world_(declare_parameter<std::string>("world_frame", "dmvio_world")),
        search_(slamcar::GridSpec{200, 200, 0.05, {-5.0, -5.0}}, readConfig()) {
        if (world_.empty()) throw std::invalid_argument("world_frame must be set");
        configureKnownBounds(declare_parameter<std::vector<double>>("known_free_bounds", std::vector<double>{}));
        const auto display = QoS(1).transient_local();
        map_pub_ = create_publisher<Grid>("~/map", display);
        path_pub_ = create_publisher<nav_msgs::msg::Path>("~/plan", display);
        trail_pub_ = create_publisher<nav_msgs::msg::Path>("~/trail", display);
        pose_pub_ = create_publisher<Pose>("~/pose", display);
        target_pub_ = create_publisher<Target>("~/target_2d", display);
        state_pub_ = create_publisher<State>("~/state", display);
        count_pub_ = create_publisher<Count>("~/snapshot_count", display);
        const auto output = declare_parameter<std::string>("command_topic", "/slam_car_step_scan/cmd_vel_preview");
        command_pub_ = create_publisher<Twist>(output, QoS(1));
        pose_sub_ = create_subscription<Pose>(
            declare_parameter<std::string>("pose_topic", "/metric_pose"), rclcpp::SensorDataQoS(),
            [this](Pose::ConstSharedPtr message) { onPose(*message); });
        cloud_sub_ = create_subscription<Cloud>(
            declare_parameter<std::string>("cloud_topic", "/dmvio/map_points"), rclcpp::SensorDataQoS(),
            [this](Cloud::ConstSharedPtr message) { onCloud(std::move(message)); });
        target_sub_ = create_subscription<Target>(
            declare_parameter<std::string>("target_topic", "/target_point"), rclcpp::SensorDataQoS(),
            [this](Target::ConstSharedPtr message) { onTarget(*message); });
        free_map_sub_ = create_subscription<Grid>(
            declare_parameter<std::string>("free_map_topic", "/slam_car_step_scan/free_map"), display,
            [this](Grid::ConstSharedPtr message) { onKnownMap(std::move(message)); });
        timer_ = create_wall_timer(100ms, [this] { tick(); });
        RCLCPP_INFO(get_logger(), "Fixed slice Z=[-0.10, 0.10] m in %s; velocity output %s",
                    world_.c_str(), output.c_str());
    }

private:
    double elapsedSeconds() const {
        return std::chrono::duration<double>(Clock::now() - started_).count();
    }

    void configureKnownBounds(const std::vector<double>& bounds) {
        if (bounds.empty()) return;
        if (bounds.size() != 4 || !std::isfinite(bounds[0]) || !std::isfinite(bounds[1]) ||
            !std::isfinite(bounds[2]) || !std::isfinite(bounds[3]) ||
            bounds[0] >= bounds[2] || bounds[1] >= bounds[3]) {
            throw std::invalid_argument("known_free_bounds must be [xmin, ymin, xmax, ymax]");
        }
        const auto& spec = search_.map().spec();
        std::vector<slamcar::Occupancy> cells(
            static_cast<std::size_t>(spec.width) * spec.height, slamcar::Occupancy::Unknown);
        const double half = spec.resolution * 0.5;
        for (int y = 0; y < spec.height; ++y) {
            for (int x = 0; x < spec.width; ++x) {
                const auto center = search_.map().center({x, y});
                if (center.x - half >= bounds[0] && center.x + half <= bounds[2] &&
                    center.y - half >= bounds[1] && center.y + half <= bounds[3]) {
                    cells[static_cast<std::size_t>(y) * spec.width + x] = slamcar::Occupancy::Free;
                }
            }
        }
        search_.setKnownMap(std::move(cells));
    }

    slamcar::StepConfig readConfig() {
        slamcar::StepConfig config;
        config.max_linear = declare_parameter("max_linear", config.max_linear);
        config.scan_angular = declare_parameter("scan_angular", config.scan_angular);
        config.robot_clearance = declare_parameter("robot_clearance", config.robot_clearance);
        config.settle_seconds = declare_parameter("settle_seconds", config.settle_seconds);
        config.observation_timeout = declare_parameter("observation_timeout", config.observation_timeout);
        config.snapshot_timeout = declare_parameter("snapshot_timeout", config.snapshot_timeout);
        return config;
    }

    void onPose(const Pose& message) {
        if (message.header.frame_id != world_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Pose frame '%s' does not match world_frame '%s'", message.header.frame_id.c_str(), world_.c_str());
            return;
        }
        const auto stamp = stampOf(message.header);
        const auto& p = message.pose.position;
        const auto& q = message.pose.orientation;
        const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
        if (!stamp || (latest_pose_ && *stamp <= latest_pose_->stamp_ns) ||
            !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(rotation.length2()) ||
            rotation.length2() < 1e-12) return;
        double roll, pitch, yaw;
        tf2::Matrix3x3(rotation.normalized()).getRPY(roll, pitch, yaw);
        latest_pose_ = slamcar::TimedPose{{{p.x, p.y}, yaw}, *stamp};
    }

    void onCloud(Cloud::ConstSharedPtr message) {
        // 行驶和扫描过程中无需解析点云，只在一圈结束后暂存最新一条合格快照。
        const auto stamp = stampOf(message->header);
        if (!stamp || !search_.canCacheSnapshot(*stamp)) return;
        if (message->header.frame_id != world_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Cumulative clouds must already be in '%s'; received '%s'",
                world_.c_str(), message->header.frame_id.c_str());
            return;
        }
        if (message->width == 0 || message->height == 0 ||
            (cloud_ && *stamp <= cloud_stamp_)) return;
        cloud_stamp_ = *stamp;
        cloud_ = std::move(message);
    }

    void onTarget(const Target& message) {
        if (message.header.frame_id != world_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Target frame '%s' does not match world_frame '%s'", message.header.frame_id.c_str(), world_.c_str());
            return;
        }
        const auto& point = message.point;
        if (!search_.setTarget({point.x, point.y, point.z}, elapsedSeconds())) return;
        auto projected = message;
        projected.point.z = 0.0;
        target_pub_->publish(projected);
        RCLCPP_INFO(get_logger(), "Accepted target (%.3f, %.3f, %.3f) m, projected to XY",
                    point.x, point.y, point.z);
    }

    void onKnownMap(Grid::ConstSharedPtr message) {
        if (message->header.frame_id != world_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Known map must be expressed in '%s'", world_.c_str());
            return;
        }
        pending_known_map_ = std::move(message);
    }

    void updateKnownMap() {
        if (!pending_known_map_) return;
        const auto map = std::move(pending_known_map_);
        try {
            search_.setKnownMap(slam_car_step_scan::sampleKnownMap(*map, search_.map().spec()));
        } catch (const std::invalid_argument& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
        }
    }

    void consumeCloud(slamcar::TimedPose pose) {
        const auto cloud = std::move(cloud_);
        try {
            const slam_car_ros::CloudXYZ xyz(*cloud);
            const auto& spec = search_.map().spec();
            std::vector<bool> occupied(static_cast<std::size_t>(spec.width) * spec.height);
            std::size_t kept = 0;
            for (std::size_t row = 0; row < cloud->height; ++row) {
                const auto* start = cloud->data.data() + row * cloud->row_step;
                for (std::size_t col = 0; col < cloud->width; ++col) {
                    kept += slamcar::markSnapshotPoint(search_.map(),
                        xyz.point(start + col * cloud->point_step), occupied);
                }
            }
            if (kept == 0) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                    "Snapshot has no points inside the grid and fixed Z slice");
            } else if (search_.acceptSnapshot(cloud_stamp_, std::move(occupied), pose)) {
                RCLCPP_INFO(get_logger(), "Accepted stopped snapshot %zu: %zu points in fixed Z slice",
                    search_.snapshotCount(), kept);
            }
        } catch (const std::invalid_argument& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
        }
    }

    void tick() {
        const auto stamp = now();
        const Stamp now_ns = stamp.nanoseconds();
        const auto elapsed = elapsedSeconds();
        std::optional<slamcar::TimedPose> pose;
        if (latest_pose_ && now_ns >= latest_pose_->stamp_ns &&
            now_ns - latest_pose_->stamp_ns <= 350'000'000) pose = latest_pose_;

        if (search_.phase() == StepPhase::WaitingForSnapshot ||
            search_.phase() == StepPhase::WaitingForFreeMap) updateKnownMap();
        const auto command = search_.tick(elapsed, pose);
        if (cloud_ && !search_.canCacheSnapshot(cloud_stamp_)) cloud_.reset();
        if (cloud_ && pose && cloud_stamp_ <= now_ns && search_.phase() == StepPhase::WaitingForSnapshot) {
            // 使用停车后的一个完整快照。这个控制周期仍然发布零速，下一周期才规划。
            updateKnownMap();
            consumeCloud(*pose);
        }

        Twist message;
        message.linear.x = command.linear;
        message.angular.z = command.angular;
        command_pub_->publish(message);
        publishView(stamp, pose);
    }

    void publishView(const rclcpp::Time& stamp, std::optional<slamcar::TimedPose> pose) {
        std_msgs::msg::Header header;
        header.frame_id = world_;
        header.stamp = stamp;
        if (pose) {
            const auto& p = pose->pose;
            pose_pub_->publish(asPose(header, p.position, p.yaw));
            if (trail_.empty() || std::hypot(p.position.x - trail_.back().x, p.position.y - trail_.back().y) >= 0.02) {
                trail_.push_back(p.position);
                if (trail_.size() > 1500) trail_.pop_front();
                trail_pub_->publish(asTrail(header, trail_));
            }
        }
        if (map_revision_ != search_.map().revision()) {
            map_pub_->publish(asGrid(header, search_.map()));
            map_revision_ = search_.map().revision();
        }
        if (last_phase_ != search_.phase()) {
            State state;
            state.data = slamcar::stepPhaseName(search_.phase());
            state_pub_->publish(state);
            RCLCPP_INFO(get_logger(), "Step scan: %s", state.data.c_str());
            last_phase_ = search_.phase();
        }
        if (last_count_ != search_.snapshotCount()) {
            Count count;
            count.data = search_.snapshotCount();
            count_pub_->publish(count);
            last_count_ = search_.snapshotCount();
        }
        path_pub_->publish(asPlan(header, search_.map(), search_.path()));
    }

    std::string world_;
    slamcar::StepSearch search_;
    Clock::time_point started_{Clock::now()};
    std::optional<slamcar::TimedPose> latest_pose_;
    Cloud::ConstSharedPtr cloud_;
    Stamp cloud_stamp_{};
    Grid::ConstSharedPtr pending_known_map_;
    std::deque<slamcar::Point2> trail_;
    std::optional<std::size_t> map_revision_, last_count_;
    std::optional<StepPhase> last_phase_;
    rclcpp::Subscription<Pose>::SharedPtr pose_sub_;
    rclcpp::Subscription<Target>::SharedPtr target_sub_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Subscription<Grid>::SharedPtr free_map_sub_;
    rclcpp::Publisher<Grid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_, trail_pub_;
    rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
    rclcpp::Publisher<Target>::SharedPtr target_pub_;
    rclcpp::Publisher<State>::SharedPtr state_pub_;
    rclcpp::Publisher<Count>::SharedPtr count_pub_;
    rclcpp::Publisher<Twist>::SharedPtr command_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchStepScanNode>());
    rclcpp::shutdown();
    return 0;
}
