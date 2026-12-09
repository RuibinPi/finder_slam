#pragma once

#include "slamcar/navigation.hpp"

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace slam_car_step_scan {

// 可信占据图使用与拍照坐标系一致的轴。目标格完全被已知空地覆盖时才允许通行。
inline std::vector<slamcar::Occupancy> sampleKnownMap(
    const nav_msgs::msg::OccupancyGrid& input, const slamcar::GridSpec& spec) {
    using slamcar::Occupancy;
    const auto& info = input.info;
    const auto& origin = info.origin.position;
    const auto& rotation = info.origin.orientation;
    if (info.width == 0 || info.height == 0 ||
        static_cast<std::size_t>(info.width) * info.height != input.data.size() ||
        !std::isfinite(info.resolution) || info.resolution <= 0 ||
        !std::isfinite(origin.x) || !std::isfinite(origin.y) ||
        !std::isfinite(rotation.x) || !std::isfinite(rotation.y) || !std::isfinite(rotation.z) ||
        !std::isfinite(rotation.w) || std::abs(rotation.x) > 1e-6 || std::abs(rotation.y) > 1e-6 ||
        std::abs(rotation.z) > 1e-6 || std::abs(std::abs(rotation.w) - 1.0) > 1e-6) {
        throw std::invalid_argument("Known map must be a valid axis-aligned OccupancyGrid");
    }
    const double resolution = std::abs(info.resolution - spec.resolution) < 1e-7
        ? spec.resolution : info.resolution;
    constexpr double edge_epsilon = 1e-8;
    std::vector<Occupancy> cells(static_cast<std::size_t>(spec.width) * spec.height, Occupancy::Unknown);
    for (int y = 0; y < spec.height; ++y) {
        const double bottom = (spec.origin.y + y * spec.resolution - origin.y) / resolution;
        const double top = bottom + spec.resolution / resolution;
        for (int x = 0; x < spec.width; ++x) {
            const double left = (spec.origin.x + x * spec.resolution - origin.x) / resolution;
            const double right = left + spec.resolution / resolution;
            if (left < -edge_epsilon || bottom < -edge_epsilon ||
                right > info.width + edge_epsilon || top > info.height + edge_epsilon) continue;
            const auto x0 = static_cast<std::size_t>(std::floor(left + edge_epsilon));
            const auto y0 = static_cast<std::size_t>(std::floor(bottom + edge_epsilon));
            const auto x1 = static_cast<std::size_t>(std::ceil(right - edge_epsilon));
            const auto y1 = static_cast<std::size_t>(std::ceil(top - edge_epsilon));
            if (x0 >= x1 || y0 >= y1) continue;
            bool all_free = true, occupied = false;
            for (auto row = y0; row < y1; ++row) {
                for (auto col = x0; col < x1; ++col) {
                    const auto value = input.data[row * info.width + col];
                    occupied = occupied || value >= 50;
                    all_free = all_free && value == 0;
                }
            }
            cells[static_cast<std::size_t>(y) * spec.width + x] =
                occupied ? Occupancy::Occupied : all_free ? Occupancy::Free : Occupancy::Unknown;
        }
    }
    return cells;
}

}  // namespace slam_car_step_scan
