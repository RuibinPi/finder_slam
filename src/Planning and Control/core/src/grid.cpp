// 将三维测距射线投影到二维地图，并把车身留距计入可通行性。
#include "slamcar/navigation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace slamcar {
namespace {

bool inside(const GridSpec& spec, Cell cell) {
    return cell.x >= 0 && cell.y >= 0 && cell.x < spec.width && cell.y < spec.height;
}

std::size_t flatIndex(const GridSpec& spec, Cell cell) {
    // 一行存满 width 个格子后换行，与占据栅格的输出顺序一致。
    return static_cast<std::size_t>(cell.y) * spec.width + cell.x;
}

Occupancy classify(int score) {
    if (score > 0) return Occupancy::Occupied;
    if (score < 0) return Occupancy::Free;
    return Occupancy::Unknown;
}

// 用 origin + t * direction 表示射线在某个轴上的坐标。
// 将 [first, last] 与该轴允许的区间求交，依次处理 X、Y、Z 后得到有效射线段。
bool clipAxis(double origin, double direction, double lower, double upper,
              double& first, double& last) {
    if (direction == 0.0) return origin >= lower && origin <= upper;
    double enter = (lower - origin) / direction;
    double exit = (upper - origin) / direction;
    if (enter > exit) std::swap(enter, exit);
    first = std::max(first, enter);
    last = std::min(last, exit);
    return first <= last;
}

bool finite(Point3 p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

}  // namespace

OccupancyGrid::OccupancyGrid(GridSpec spec) : spec_(spec) {
    // 检查地图尺寸、单位和索引范围，避免无效参数导致坐标转换或索引溢出。
    if (spec.width <= 0 || spec.height <= 0 ||
        !std::isfinite(spec.resolution) || spec.resolution <= 0 ||
        !std::isfinite(spec.origin.x) || !std::isfinite(spec.origin.y) ||
        spec.width > std::numeric_limits<int>::max() / spec.height ||
        !std::isfinite(spec.origin.x + spec.resolution * spec.width) ||
        !std::isfinite(spec.origin.y + spec.resolution * spec.height)) {
        throw std::invalid_argument("Invalid grid dimensions, resolution or origin");
    }
    // 初始证据全部是零，表示小车刚启动时整张地图尚未被观测。
    evidence_.resize(static_cast<std::size_t>(spec.width) * spec.height);
}

bool OccupancyGrid::contains(Cell cell) const { return inside(spec_, cell); }

std::size_t OccupancyGrid::index(Cell cell) const { return flatIndex(spec_, cell); }

std::optional<Cell> OccupancyGrid::cellAt(Point2 point) const {
    // 先减地图原点，再把米换成格子数。通过边界检查后，小数部分可直接舍去。
    const double x = (point.x - spec_.origin.x) / spec_.resolution;
    const double y = (point.y - spec_.origin.y) / spec_.resolution;
    if (!(x >= 0 && y >= 0 && x < spec_.width && y < spec_.height)) return std::nullopt;
    return Cell{static_cast<int>(x), static_cast<int>(y)};
}

Point2 OccupancyGrid::center(Cell cell) const {
    // 用半格偏移取格心，给路径跟踪提供以米为单位的目标点。
    return {spec_.origin.x + (cell.x + 0.5) * spec_.resolution,
            spec_.origin.y + (cell.y + 0.5) * spec_.resolution};
}

Occupancy OccupancyGrid::at(Cell cell) const {
    // 地图外没有观测信息；后续的可通行地图会把这类区域纳入车体留距检查。
    return contains(cell) ? classify(evidence_[index(cell)]) : Occupancy::Unknown;
}

void OccupancyGrid::set(Cell cell, Occupancy occupancy) {
    if (!contains(cell)) throw std::out_of_range("Cell outside map");
    auto& score = evidence_[index(cell)];
    if (classify(score) != occupancy) ++revision_;
    score = occupancy == Occupancy::Occupied ? 3 : occupancy == Occupancy::Free ? -3 : 0;
}

void OccupancyGrid::integrateScan(Point3 origin, const std::vector<Point3>& points,
                                  MappingConfig config) {
    if (!finite(origin) || !std::isfinite(config.min_obstacle_height) ||
        !std::isfinite(config.max_obstacle_height) || !std::isfinite(config.max_range) ||
        config.min_obstacle_height >= config.max_obstacle_height || config.max_range <= 0) {
        throw std::invalid_argument("Invalid scan origin or mapping bounds");
    }

    const double map_right = spec_.origin.x + spec_.width * spec_.resolution;
    const double map_top = spec_.origin.y + spec_.height * spec_.resolution;
    // 射线段已裁到地图内。上、右边界的端点归入最后一个格，避免边界舍入导致越界。
    const auto rayCell = [&](Point2 p) {
        const double x = std::clamp((p.x - spec_.origin.x) / spec_.resolution,
                                    0.0, static_cast<double>(spec_.width - 1));
        const double y = std::clamp((p.y - spec_.origin.y) / spec_.resolution,
                                    0.0, static_cast<double>(spec_.height - 1));
        return Cell{static_cast<int>(x), static_cast<int>(y)};
    };

    // 每帧同一格只累计一次证据，避免点云密度影响权重。
    // 帧内标记为 0 未覆盖、1 射线经过、2 有回波命中；同一格有命中时优先判它占据。
    std::vector<std::uint8_t> votes(evidence_.size());
    std::vector<std::size_t> touched;
    const auto vote = [&](Cell cell, std::uint8_t value) {
        const auto i = index(cell);
        if (votes[i] == 0) touched.push_back(i);
        votes[i] = std::max(votes[i], value);
    };

    for (Point3 point : points) {
        // 丢弃无效点和几乎为零的测距，避免除以零。
        if (!finite(point)) continue;
        const Point3 d{point.x - origin.x, point.y - origin.y, point.z - origin.z};
        const double range = std::hypot(d.x, d.y, d.z);
        if (!std::isfinite(range) || range < 1e-6) continue;

        // t=0 是传感器，t=1 是实测回波。先按测距范围截断，再按地图边界和碰撞高度裁剪。
        // 高于车顶或低于碰撞高度的回波，其射线只有穿过碰撞高度带的部分可作为空闲证据。
        double first = 0.0;
        double last = std::min(1.0, config.max_range / range);
        if (!clipAxis(origin.x, d.x, spec_.origin.x, map_right, first, last) ||
            !clipAxis(origin.y, d.y, spec_.origin.y, map_top, first, last) ||
            !clipAxis(origin.z, d.z, config.min_obstacle_height,
                      config.max_obstacle_height, first, last)) continue;

        // 只有有效范围内的真实回波才占据端点。被量程、地图或高度带截断时，只记录经过的空地。
        const auto hit = cellAt({point.x, point.y});
        const bool obstacle = range <= config.max_range && last == 1.0 && hit.has_value() &&
            point.z >= config.min_obstacle_height && point.z <= config.max_obstacle_height;
        Cell cell = rayCell({origin.x + first * d.x, origin.y + first * d.y});
        const Cell end = obstacle ? *hit : rayCell({origin.x + last * d.x, origin.y + last * d.y});

        // 按射线与下一条网格线的交点推进，逐格经过实际射线穿过的单元（数字微分分析法）。
        // 当同时碰到行线和列线时沿对角进入下一格，到端点即停，不更新障碍后方。
        const int sx = d.x > 0 ? 1 : -1, sy = d.y > 0 ? 1 : -1;
        const auto crossing = [&](int coordinate, int step, double base, double start, double delta) {
            return (base + (coordinate + (step > 0)) * spec_.resolution - start) / delta;
        };
        const double never = std::numeric_limits<double>::infinity();
        while (cell != end) {
            vote(cell, 1);
            const double x = cell.x == end.x ? never : crossing(cell.x, sx, spec_.origin.x, origin.x, d.x);
            const double y = cell.y == end.y ? never : crossing(cell.y, sy, spec_.origin.y, origin.y, d.y);
            if (x <= y) cell.x += sx;
            if (y <= x) cell.y += sy;
        }
        vote(end, obstacle ? 2 : 1);
    }

    // 跨帧证据限制在 [-6, 6]。命中可立即把原来的空地改成障碍，清除障碍需要持续的空闲观测。
    // 只处理本帧触及的格子；累计分数改变但三态分类没变时，规划缓存仍然有效。
    bool changed = false;
    for (auto i : touched) {
        const int previous = evidence_[i];
        const int next = votes[i] == 2 ? std::clamp(previous + 2, 3, 6)
                                       : std::max(previous - 1, -6);
        evidence_[i] = static_cast<std::int8_t>(next);
        changed = changed || classify(previous) != classify(next);
    }
    if (changed) ++revision_;
}

std::vector<std::int8_t> OccupancyGrid::occupancyData() const {
    std::vector<std::int8_t> result;
    result.reserve(evidence_.size());
    for (auto value : evidence_) result.push_back(static_cast<std::int8_t>(classify(value)));
    return result;
}

CostGrid::CostGrid(const OccupancyGrid& map, double clearance)
    : spec_(map.spec()), passable_(static_cast<std::size_t>(spec_.width) * spec_.height) {
    if (!std::isfinite(clearance) || clearance < 0) {
        throw std::invalid_argument("Robot clearance must be finite and nonnegative");
    }
    const double in_cells = clearance / spec_.resolution;
    // 地图比车体留距还窄时，没有能容纳车体的格子，保留全阻断的结果。
    if (in_cells > std::min(spec_.width, spec_.height) / 2.0) return;
    const int reach = static_cast<int>(std::ceil(in_cells + 0.5));
    std::vector<Cell> footprint;
    // 先列出与车体圆相交的相对格子。减去半格得到圆心到格子方形边界的最短距离。
    for (int y = -reach; y <= reach; ++y) {
        for (int x = -reach; x <= reach; ++x) {
            const double dx = std::max(0.0, std::abs(x) - 0.5);
            const double dy = std::max(0.0, std::abs(y) - 0.5);
            if (std::hypot(dx, dy) <= in_cells) footprint.push_back({x, y});
        }
    }

    // 再把同一个车体轮廓放到每个已知空格上。轮廓碰到障碍、未知区域或图外都不可通行。
    for (int y = 0; y < spec_.height; ++y) {
        for (int x = 0; x < spec_.width; ++x) {
            if (map.at({x, y}) != Occupancy::Free) continue;
            passable_[flatIndex(spec_, {x, y})] = std::all_of(footprint.begin(), footprint.end(),
                [&](Cell offset) { return map.at({x + offset.x, y + offset.y}) == Occupancy::Free; });
        }
    }
}

bool CostGrid::passable(Cell cell) const {
    return inside(spec_, cell) && passable_[flatIndex(spec_, cell)];
}

bool CostGrid::canStep(Cell from, Cell to) const {
    if (!passable(from) || !passable(to)) return false;
    const int dx = std::abs(to.x - from.x), dy = std::abs(to.y - from.y);
    if (dx > 1 || dy > 1) return false;
    // 斜走时两个侧格都要留得下车身，避免从相邻障碍的角之间挤过去。
    return dx == 0 || dy == 0 || (passable({from.x, to.y}) && passable({to.x, from.y}));
}

}  // namespace slamcar
