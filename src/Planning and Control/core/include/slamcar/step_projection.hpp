#pragma once

#include "slamcar/navigation.hpp"

#include <cmath>

namespace slamcar {

// 累计点云已在世界坐标系中。格子按固定高度带取落点，不建立扫描射线。
inline bool markSnapshotPoint(const OccupancyGrid& map, Point3 point, std::vector<bool>& occupied) {
    if (!std::isfinite(point.z) || std::abs(point.z) > 0.10 + 1e-8) return false;
    const auto cell = map.cellAt({point.x, point.y});
    if (!cell) return false;
    occupied[static_cast<std::size_t>(cell->y) * map.spec().width + cell->x] = true;
    return true;
}

}  // namespace slamcar
