// 自主寻物的规划与控制：选观察点、规划路线、确认目标、选停车点、跟踪路线。
#include "slamcar/navigation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace slamcar {
namespace {

constexpr double pi = 3.14159265358979323846;
// 前四项是正交邻居，后四项是对角邻居。
// 搜索路径时用八邻域，判断空地是否紧邻未知区时只看前四项。
constexpr std::array<Cell, 8> neighbors{{{1, 0}, {-1, 0}, {0, 1}, {0, -1},
                                        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};

Cell offset(Cell a, Cell b) { return {a.x + b.x, a.y + b.y}; }

double distance(Point2 a, Point2 b) { return std::hypot(a.x - b.x, a.y - b.y); }

// 到格心的容许误差随地图分辨率调整，同一误差也用于给目标停车范围留余量。
double goalTolerance(const GridSpec& spec, const NavigationConfig& config) {
    // 分段预览的低速底盘按约三厘米接收路点，避免反复追点。
    if (config.external_observation) return std::min(0.035, spec.resolution * 0.65);
    return std::min(0.10, spec.resolution * 0.10);
}

int index(const GridSpec& spec, Cell p) { return p.y * spec.width + p.x; }

Cell cellAtIndex(const GridSpec& spec, int i) { return {i % spec.width, i / spec.width}; }

struct QueueEntry {
    double priority, distance;  // priority = 已走距离 g + 到目标的估计距离 h。
    int index;
    // priority_queue 默认大值先出队，反转比较后优先扩展估计总距离最小的格子。
    bool operator<(const QueueEntry& other) const { return priority > other.priority; }
};

struct SearchResult {
    std::vector<double> distance;  // 从起点到各格的最短已知路程，未到达时为无穷大。
    std::vector<int> parent;       // 到达该格的前一个格子，用于逆向还原路径。
};

// 有指定终点时用 A*；终点为空时启发值为零，相当于 Dijkstra，计算所有可达格的路程。
// 选探索点或停车点时可复用这张路程表，避免对每个候选点单独运行一遍 A*。
SearchResult search(const CostGrid& costs, Cell start, std::optional<Cell> goal) {
    const auto& spec = costs.spec();
    const auto size = static_cast<std::size_t>(spec.width) * spec.height;
    SearchResult result{std::vector<double>(size, std::numeric_limits<double>::infinity()),
                        std::vector<int>(size, -1)};
    if (!costs.passable(start)) return result;

    // 欧氏距离是无障碍直线路程，作为 A* 启发值不会高估绕障后的路程。
    const auto heuristic = [&](Cell cell) {
        return goal ? std::hypot(cell.x - goal->x, cell.y - goal->y) * spec.resolution : 0.0;
    };
    std::priority_queue<QueueEntry> pending;
    const int start_index = index(spec, start);
    result.distance[start_index] = 0.0;
    pending.push({heuristic(start), 0.0, start_index});
    while (!pending.empty()) {
        const auto current = pending.top();
        pending.pop();
        // 同一格可能因找到更短路线而多次入队。旧队列项不用再扩展。
        if (current.distance > result.distance[current.index]) continue;
        const Cell cell = cellAtIndex(spec, current.index);
        if (goal && cell == *goal) break;

        for (Cell delta : neighbors) {
            const Cell next = offset(cell, delta);
            if (!costs.canStep(cell, next)) continue;
            const int next_index = index(spec, next);
            // 正交移动一格边长，斜向移动一格对角线；两者统一以米累计。
            const double travel = current.distance + spec.resolution * std::hypot(delta.x, delta.y);
            if (travel >= result.distance[next_index]) continue;
            result.distance[next_index] = travel;
            result.parent[next_index] = current.index;
            pending.push({travel + heuristic(next), travel, next_index});
        }
    }
    return result;
}

// 按 Bresenham 算法遍历两格之间的数字直线。
// 每一步交给调用方裁决，回调返回 false 时立即终止，可复用于通行和视线检查。
template <typename Visitor>
bool alongLine(Cell from, Cell to, Visitor visit) {
    const int dx = std::abs(to.x - from.x), sx = from.x < to.x ? 1 : -1;
    const int dy = -std::abs(to.y - from.y), sy = from.y < to.y ? 1 : -1;
    std::int64_t error = static_cast<std::int64_t>(dx) + dy;
    while (from != to) {
        Cell next = from;
        const auto twice = 2 * error;
        if (twice >= dy) { error += dy; next.x += sx; }
        if (twice <= dx) { error += dx; next.y += sy; }
        if (!visit(from, next)) return false;
        from = next;
    }
    return true;
}

bool safeLine(const CostGrid& costs, Cell from, Cell to) {
    // 行驶线路使用已经考虑了车体留距的栅格，沿途仍然禁止斜向穿角。
    return costs.passable(from) && alongLine(from, to,
        [&](Cell a, Cell b) { return costs.canStep(a, b); });
}

bool visible(const OccupancyGrid& map, Cell from, Cell to) {
    // 视线只用原始占据栅格。中间格必须是已知空地；终点可以是物体占据的格子。
    return map.at(from) == Occupancy::Free && alongLine(from, to, [&](Cell a, Cell b) {
        if (a.x != b.x && a.y != b.y &&
            (map.at({a.x, b.y}) != Occupancy::Free || map.at({b.x, a.y}) != Occupancy::Free)) {
            return false;
        }
        return b == to || map.at(b) == Occupancy::Free;
    });
}

std::vector<Cell> simplify(const CostGrid& costs, const std::vector<Cell>& path) {
    // 将连续可直连的格子合并成一段，减少逐格跟踪造成的微小转向。
    // 原始 A* 路线由 Mission 单独保留，地图变化时仍可逐格检查。
    std::vector<Cell> result{path.front()};
    for (std::size_t cursor = 0; cursor + 1 < path.size();) {
        std::size_t next = cursor + 1;
        while (next + 1 < path.size() && safeLine(costs, path[cursor], path[next + 1])) ++next;
        result.push_back(path[next]);
        cursor = next;
    }
    return result;
}

std::optional<Cell> approachGoal(const OccupancyGrid& map, const NavigationConfig& cfg,
                                 const SearchResult& reachable, Point2 target) {
    const auto target_cell = map.cellAt(target);
    if (!target_cell) return std::nullopt;
    const auto& spec = map.spec();
    std::optional<Cell> best;
    double best_score = std::numeric_limits<double>::infinity();
    const double preferred = (cfg.approach_min + cfg.approach_max) / 2;
    const double tolerance = goalTolerance(spec, cfg);
    // 候选点需要能走到、能看到目标，并落在合适的停车距离内。
    // 给格心的距离上下界各留一份跟踪误差，以免停车时越出允许范围。
    for (int i = 0; i < static_cast<int>(reachable.distance.size()); ++i) {
        const Cell cell = cellAtIndex(spec, i);
        const double standoff = distance(map.center(cell), target);
        // 优先选择路程短的点；路程相近时更偏向停车距离范围的中间值。
        const double score = reachable.distance[i] + 0.4 * std::abs(standoff - preferred);
        if (standoff < cfg.approach_min + tolerance || standoff > cfg.approach_max - tolerance ||
            score >= best_score || !visible(map, cell, *target_cell)) continue;
        best = cell;
        best_score = score;
    }
    return best;
}

std::optional<Cell> explorationGoal(const OccupancyGrid& map, const NavigationConfig& cfg,
                                    const SearchResult& reachable, const std::vector<Cell>& scanned) {
    const auto& spec = map.spec();
    const int size = static_cast<int>(reachable.distance.size());
    const auto covered = [&](Cell cell, double radius) {
        // 既要离历史观察点足够近，也要有无遮挡的视线。墙另一侧需要另行补扫。
        return std::any_of(scanned.begin(), scanned.end(), [&](Cell viewpoint) {
            return distance(map.center(cell), map.center(viewpoint)) <= radius &&
                visible(map, viewpoint, cell);
        });
    };
    std::vector<bool> frontier(size);
    // 前沿是“已知空地中紧邻未知区域的格子”。地图外没有可探索格，不算前沿。
    for (int i = 0; i < size; ++i) {
        const Cell cell = cellAtIndex(spec, i);
        if (map.at(cell) != Occupancy::Free) continue;
        frontier[i] = std::any_of(neighbors.begin(), neighbors.begin() + 4, [&](Cell delta) {
            const Cell adjacent = offset(cell, delta);
            return map.contains(adjacent) && map.at(adjacent) == Occupancy::Unknown;
        });
    }

    // 小车中心停在前沿后方的已知空地，给车身与未知区域之间留出空间。
    const double backoff = std::max(0.35, 2.0 * cfg.robot_clearance + spec.resolution);
    const int radius = static_cast<int>(std::ceil(std::min(backoff / spec.resolution,
        static_cast<double>(std::max(spec.width, spec.height)))));
    std::optional<Cell> best;
    double best_score = std::numeric_limits<double>::infinity();
    for (int i = 0; i < size; ++i) {
        if (!frontier[i]) continue;
        // 用队列式遍历合并相邻前沿。入队时清标记，保证同一个格子不会被处理两次。
        std::vector<Cell> cluster{cellAtIndex(spec, i)};
        frontier[i] = false;
        for (std::size_t j = 0; j < cluster.size(); ++j) {
            const Cell member = cluster[j];
            for (Cell delta : neighbors) {
                const Cell next = offset(member, delta);
                if (!map.contains(next) || !frontier[index(spec, next)]) continue;
                frontier[index(spec, next)] = false;
                cluster.push_back(next);
            }
        }
        // 较大的前沿可能打开更大的未知区域，给评分一些奖励并设上限。
        const double gain = std::min(0.5, 0.015 * cluster.size());
        for (Cell member : cluster) {
            for (int y = std::max(0, member.y - radius); y <= std::min(spec.height - 1, member.y + radius); ++y) {
                for (int x = std::max(0, member.x - radius); x <= std::min(spec.width - 1, member.x + radius); ++x) {
                    const Cell viewpoint{x, y};
                    const double offset_distance = distance(map.center(member), map.center(viewpoint));
                    // 评分越小越好：综合可走路程、观察点到前沿的距离和前沿奖励。
                    const double score = reachable.distance[index(spec, viewpoint)] + offset_distance - gain;
                    if (offset_distance > backoff || score >= best_score ||
                        covered(viewpoint, std::max(0.28, 2 * spec.resolution)) ||
                        !visible(map, viewpoint, member)) continue;
                    best = viewpoint;
                    best_score = score;
                }
            }
        }
    }
    if (best) return best;

    // 没有合适的前沿时，去已知区域中尚未近距离观测的位置补扫，避免漏掉相机未看到的角落。
    for (int i = 0; i < size; ++i) {
        if (reachable.distance[i] >= best_score) continue;
        const Cell cell = cellAtIndex(spec, i);
        if (covered(cell, cfg.coverage_spacing)) continue;
        best = cell;
        best_score = reachable.distance[i];
    }
    return best;
}

}  // namespace

std::vector<Cell> aStar(const CostGrid& costs, Cell start, Cell goal) {
    if (!costs.passable(start) || !costs.passable(goal)) return {};
    const auto& spec = costs.spec();
    const auto nodes = search(costs, start, goal);
    int cursor = index(spec, goal);
    if (!std::isfinite(nodes.distance[cursor])) return {};
    std::vector<Cell> path;
    // 搜索记录的是前驱，从终点倒推到起点后翻转，得到车实际要走的顺序。
    for (; cursor >= 0; cursor = nodes.parent[cursor]) path.push_back(cellAtIndex(spec, cursor));
    std::reverse(path.begin(), path.end());
    return path;
}

const char* stateName(State state) {
    switch (state) {
        case State::WaitingForPose: return "waiting_for_pose";
        case State::WaitingForMap: return "waiting_for_map";
        case State::Exploring: return "exploring";
        case State::Scanning: return "scanning";
        case State::ApproachingTarget: return "approaching_target";
        case State::Arrived: return "arrived";
        case State::NotFound: return "not_found";
        case State::TargetUnreachable: return "target_unreachable";
    }
    return "unknown";
}

Mission::Mission(const OccupancyGrid& map, NavigationConfig config) : map_(map), config_(config) {
    // 在任务创建时检查控制和识别参数，避免运行中产生负速度上限或无效的确认窗口。
    const std::array<double, 9> positive{{config.coverage_spacing, config.approach_min,
        config.approach_max, config.max_linear, config.max_angular, config.scan_angular,
        config.detection_radius, config.detection_max_age, config.robot_clearance}};
    if (!std::all_of(positive.begin(), positive.end(), [](double v) { return std::isfinite(v) && v > 0; }) ||
        config.approach_min >= config.approach_max || config.scan_angular > config.max_angular ||
        !(config.detection_confidence >= 0.0 && config.detection_confidence <= 1.0) ||
        config.confirmation_frames < 1) throw std::invalid_argument("Invalid navigation configuration");
}

void Mission::observe(double now, const Detection& detection) {
    // 只使用在地图内、可信且时效合格的检测。相同时间戳的回调视为同一帧。
    if (target_ || !map_.cellAt(detection.position) || !std::isfinite(detection.stamp) ||
        !std::isfinite(detection.confidence) || detection.confidence < config_.detection_confidence ||
        detection.confidence > 1 || detection.stamp > now || now - detection.stamp > config_.detection_max_age ||
        (last_detection_ && detection.stamp <= *last_detection_)) return;

    // 前后两次检测隔太久，或者新位置离当前候选太远，从本次观测重新累计。
    if (!last_detection_ || detection.stamp - *last_detection_ > config_.detection_max_age ||
        distance(candidate_, detection.position) > config_.detection_radius) {
        candidate_ = detection.position;
        detection_count_ = 0;
    }
    last_detection_ = detection.stamp;
    ++detection_count_;
    // 用递推均值融合位置，省去保存全部历史检测，也可减小单帧测距抖动。
    candidate_.x += (detection.position.x - candidate_.x) / detection_count_;
    candidate_.y += (detection.position.y - candidate_.y) / detection_count_;
    if (detection_count_ >= config_.confirmation_frames) {
        // 确认后退出当前的探索路线或观察转圈，让下一次选点优先考虑接近目标。
        setTarget(candidate_);
    }
}

bool Mission::setTarget(Point2 position) {
    if (target_ || !map_.cellAt(position)) return false;
    target_ = position;
    clearPlan();
    return true;
}

void Mission::refreshCosts() {
    // 重新计算能容纳车体的格子，并记下所对应的地图版本。
    costs_.emplace(map_, config_.robot_clearance);
    cost_revision_ = map_.revision();
}

void Mission::clearPlan() {
    // 仅清当前行驶或扫描任务。已经完成的观察点和已确认目标仍用于后续选点。
    path_.clear();
    waypoints_.clear();
    goal_.reset();
    next_waypoint_ = 0;
    approach_ = scanning_ = false;
}

void Mission::recordObservation(Pose2 pose) {
    if (const auto observed = map_.cellAt(pose.position)) {
        if (std::find(scanned_.begin(), scanned_.end(), *observed) == scanned_.end()) {
            scanned_.push_back(*observed);
        }
    }
    clearPlan();
    failed_start_.reset();
}

bool Mission::installPlan(Cell start, Cell goal, bool approach) {
    auto path = aStar(*costs_, start, goal);
    if (path.empty()) return false;
    path_ = std::move(path);
    waypoints_ = simplify(*costs_, path_);
    // 路线包含起始格。存在后续路点时从下一个点跟踪，避免先回头对准起始格的格心。
    next_waypoint_ = waypoints_.size() > 1 ? 1 : 0;
    goal_ = goal;
    approach_ = approach;
    scanning_ = false;
    return true;
}

bool Mission::choosePlan(Cell start) {
    const auto reachable = search(*costs_, start, std::nullopt);
    if (target_) {
        const auto goal = approachGoal(map_, config_, reachable, *target_);
        if (goal && installPlan(start, *goal, true)) return true;
    }
    // 目标附近暂时没有可停车路线时，继续探索，希望补足通道或目标周围的地图。
    const auto goal = explorationGoal(map_, config_, reachable, scanned_);
    return goal && installPlan(start, *goal, false);
}

Velocity Mission::follow(Pose2 pose) {
    state_ = approach_ ? State::ApproachingTarget : State::Exploring;
    const double tolerance = goalTolerance(map_.spec(), config_);
    while (next_waypoint_ < waypoints_.size()) {
        const Point2 point = map_.center(waypoints_[next_waypoint_]);
        const double remaining = distance(pose.position, point);
        if (remaining < tolerance) { ++next_waypoint_; continue; }

        // 先求目标方向，再把车头的角度误差化到 [-π, π]，使小车总是向较短方向转。
        const double heading = std::atan2(point.y - pose.position.y, point.x - pose.position.x);
        const double error = std::remainder(heading - pose.yaw, 2 * pi);
        const double angular = std::clamp(2.5 * error, -config_.max_angular, config_.max_angular);
        // 朝向偏差大时原地转。对准后前进，越接近路点越慢，避免越过拐点。
        const double linear = std::abs(error) < 0.40 ? std::min(config_.max_linear, 2 * remaining) : 0.0;
        return {linear, angular};
    }
    if (approach_) {
        // 到达停车点后只在原地调整朝向，使车头对着目标；角度误差合格后结束任务。
        const double heading = std::atan2(target_->y - pose.position.y, target_->x - pose.position.x);
        const double error = std::remainder(heading - pose.yaw, 2 * pi);
        if (std::abs(error) > 0.12) {
            return {0.0, std::clamp(2.5 * error, -config_.max_angular, config_.max_angular)};
        }
        state_ = State::Arrived;
        return {};
    }
    if (config_.external_observation) {
        state_ = State::Scanning;
        return {};
    }
    // 到达探索点时启动原地观察，转角从当前位姿开始累计。
    scanning_ = true;
    scan_yaw_ = pose.yaw;
    scan_progress_ = 0.0;
    return scan(pose);
}

Velocity Mission::scan(Pose2 pose) {
    state_ = State::Scanning;
    // 用每两次定位的角度差累计转角，避免朝向跨过 -π 或 π 时把跳变误当成转了一圈。
    scan_progress_ = std::max(0.0, scan_progress_ + std::remainder(pose.yaw - scan_yaw_, 2 * pi));
    scan_yaw_ = pose.yaw;
    if (scan_progress_ < 2 * pi - 0.08) return {0.0, config_.scan_angular};
    // 观察完成后，保存观察点并在下一控制周期重新选择路线。
    scanned_.push_back(*goal_);
    clearPlan();
    return {};
}

bool Mission::motionAllowed(Pose2 pose, Velocity command) const {
    // 圆形车体在同一格原地旋转时不改变覆盖范围。前进时预估接下来 0.22 秒的轨迹。
    if (command.linear == 0.0) return true;
    auto previous = map_.cellAt(pose.position);
    const int samples = std::max(5, static_cast<int>(std::ceil(
        0.22 * command.linear / (0.35 * map_.spec().resolution))));
    const double dt = 0.22 / samples;
    // 按栅格大小选择采样数，逐小段检查差速车运动的弧线，防止跳过中间的阻断格。
    for (int i = 0; i < samples; ++i) {
        const double half_turn = command.angular * dt / 2;
        pose.position.x += command.linear * dt * std::cos(pose.yaw + half_turn);
        pose.position.y += command.linear * dt * std::sin(pose.yaw + half_turn);
        pose.yaw += 2 * half_turn;
        const auto cell = map_.cellAt(pose.position);
        if (!previous || !cell || !costs_->canStep(*previous, *cell)) return false;
        previous = cell;
    }
    return true;
}

Velocity Mission::tick(double now, std::optional<Pose2> pose, std::optional<Detection> detection) {
    // 到达后维持零速度。定位丢失时也立即停车，并丢弃可能已不合适的路线。
    if (state_ == State::Arrived) return {};
    if (!std::isfinite(now) || !pose || !std::isfinite(pose->yaw) ||
        !std::isfinite(pose->position.x) || !std::isfinite(pose->position.y)) {
        clearPlan();
        state_ = State::WaitingForPose;
        return {};
    }
    if (detection) observe(now, *detection);
    const bool changed = !costs_ || cost_revision_ != map_.revision();
    if (changed) refreshCosts();
    const auto start = map_.cellAt(pose->position);
    if (!start || !costs_->passable(*start)) {
        clearPlan();
        state_ = State::WaitingForMap;
        return {};
    }

    // 地图更新时核查原路线、下一段直连路点和目标视线。任一失效就清掉路线重新规划。
    if (changed && goal_ && !scanning_) {
        const bool path_clear = std::all_of(path_.begin(), path_.end(),
            [&](Cell cell) { return costs_->passable(cell); });
        const bool next_clear = next_waypoint_ >= waypoints_.size() ||
            safeLine(*costs_, *start, waypoints_[next_waypoint_]);
        const bool target_visible = !approach_ || visible(map_, *goal_, *map_.cellAt(*target_));
        if (!path_clear || !next_clear || !target_visible) clearPlan();
    }

    // 没有路线时按当前位姿选点。同一个起始格、地图版本和目标状态下，不重复搜索已知无解的任务。
    if (!goal_) {
        const bool already_failed = failed_start_ == start && failed_revision_ == cost_revision_ &&
            failed_with_target_ == target_.has_value();
        if (already_failed || !choosePlan(*start)) {
            failed_start_ = start;
            failed_revision_ = cost_revision_;
            failed_with_target_ = target_.has_value();
            state_ = target_ ? State::TargetUnreachable : State::NotFound;
            return {};
        }
        failed_start_.reset();
    }

    // 根据状态执行观察或跟踪。预测前进会碰到阻断格时，抑制线速度并保留当前转向。
    auto command = scanning_ ? scan(*pose) : follow(*pose);
    if (!motionAllowed(*pose, command)) command.linear = 0.0;
    return command;
}

}  // namespace slamcar
