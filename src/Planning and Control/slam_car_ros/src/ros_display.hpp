#pragma once

#include "slamcar/navigation.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/header.hpp>

#include <cmath>
#include <cstdint>

namespace slam_car_ros {

inline geometry_msgs::msg::PoseStamped asPose(
    const std_msgs::msg::Header& header, slamcar::Point2 point, double yaw = 0.0) {
    geometry_msgs::msg::PoseStamped message;
    message.header = header;
    message.pose.position.x = point.x;
    message.pose.position.y = point.y;
    message.pose.orientation.z = std::sin(yaw * 0.5);
    message.pose.orientation.w = std::cos(yaw * 0.5);
    return message;
}

inline nav_msgs::msg::OccupancyGrid asGrid(
    const std_msgs::msg::Header& header, const slamcar::OccupancyGrid& map) {
    nav_msgs::msg::OccupancyGrid message;
    message.header = header;
    const auto& spec = map.spec();
    message.info.width = static_cast<std::uint32_t>(spec.width);
    message.info.height = static_cast<std::uint32_t>(spec.height);
    message.info.resolution = static_cast<float>(spec.resolution);
    message.info.origin.position.x = spec.origin.x;
    message.info.origin.position.y = spec.origin.y;
    message.info.origin.orientation.w = 1.0;
    message.data = map.occupancyData();
    return message;
}

inline nav_msgs::msg::Path asPlan(const std_msgs::msg::Header& header,
                                 const slamcar::OccupancyGrid& map,
                                 const std::vector<slamcar::Cell>& cells) {
    nav_msgs::msg::Path message;
    message.header = header;
    message.poses.reserve(cells.size());
    for (const auto cell : cells) {
        message.poses.push_back(asPose(header, map.center(cell)));
    }
    return message;
}

template<class Points>
nav_msgs::msg::Path asTrail(const std_msgs::msg::Header& header, const Points& points) {
    nav_msgs::msg::Path message;
    message.header = header;
    message.poses.reserve(points.size());
    for (const auto point : points) {
        message.poses.push_back(asPose(header, point));
    }
    return message;
}

}  // namespace slam_car_ros
