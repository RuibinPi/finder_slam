#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace slamcar {

// 平面点和三维点使用米。建图和规划接口中的位置统一在 map 坐标系下。
struct Point2 { double x{}, y{}; };
struct Point3 { double x{}, y{}, z{}; };
// yaw 使用弧度，从地图正 X 方向量起，逆时针为正。
struct Pose2 { Point2 position; double yaw{}; };
// linear 为车体前进速度（m/s），angular 为绕竖直轴的转速（rad/s），左转为正。
struct Velocity { double linear{}, angular{}; };

// x 是栅格列号，y 是栅格行号，与以米表示的 Point2 分开使用。
struct Cell {
    int x{}, y{};
    bool operator==(Cell other) const { return x == other.x && y == other.y; }
    bool operator!=(Cell other) const { return !(*this == other); }
};

// 取值与 ROS 2 占据栅格兼容，便于将建图结果发布给导航或 RViz。
enum class Occupancy : std::int8_t { Unknown = -1, Free = 0, Occupied = 100 };

struct GridSpec {
    int width{}, height{};  // 地图的列数和行数。
    double resolution{};   // 一个格子的边长，单位为米。
    Point2 origin;         // (0, 0) 格左下角在 map 坐标系中的位置。
};

struct MappingConfig {
    double min_obstacle_height{0.05};  // 碰撞高度带的下界，单位为米，用于排除地面回波。
    double max_obstacle_height{0.55};  // 碰撞高度带的上界，按车身和载荷的高度调整。
    double max_range{4.0};            // 传感器允许更新地图的最大三维距离，单位为米。
};

// 每格保存跨帧积累的观测证据，规划只读空闲、占据和未知三种分类。
class OccupancyGrid {
public:
    explicit OccupancyGrid(GridSpec spec);

    const GridSpec& spec() const { return spec_; }
    // 格子的分类改变时才递增，供规划器判断是否要刷新地图。
    std::size_t revision() const { return revision_; }
    bool contains(Cell cell) const;
    // 坐标落在地图外或输入无效时返回空值。
    std::optional<Cell> cellAt(Point2 point) const;
    Point2 center(Cell cell) const;
    Occupancy at(Cell cell) const;
    // 直接指定单格分类，适合导入已知地图或搭建测试场景。
    void set(Cell cell, Occupancy occupancy);

    // 原点和回波属于同一帧，调用前按采集时间把它们都变换到 map 坐标系。
    // 根据射线更新观测到的空地和障碍，未被射线覆盖的格子保留当前状态。
    void integrateScan(Point3 origin, const std::vector<Point3>& points,
                       MappingConfig config = {});
    // 从 (0, 0) 开始按行展开，每行先遍历 X 方向，再换到下一行。
    std::vector<std::int8_t> occupancyData() const;

private:
    std::size_t index(Cell cell) const;
    GridSpec spec_;
    std::vector<std::int8_t> evidence_;  // 负值为空闲证据，正值为占据证据，零为未知。
    std::size_t revision_{};
};

// 把车体外形近似为圆。圆覆盖的格子全是已知空地时，车体中心才允许放在该格。
class CostGrid {
public:
    CostGrid(const OccupancyGrid& map, double robot_clearance);
    bool passable(Cell cell) const;
    // 检查相邻两格能否通行，斜向移动时同时检查两侧的正交相邻格。
    bool canStep(Cell from, Cell to) const;
    const GridSpec& spec() const { return spec_; }

private:
    GridSpec spec_;
    std::vector<bool> passable_;
};

// 在已考虑车体留距的栅格上运行 A*，返回含起终点的路径。空路径表示无法到达。
std::vector<Cell> aStar(const CostGrid& costs, Cell start, Cell goal);

struct Detection {
    Point2 position;       // YOLO 检测经过测距和坐标变换后得到的地图平面位置。
    double confidence{};  // 目标置信度，范围为 [0, 1]，目标类别由调用方事先筛选。
    double stamp{};       // 图像采集时间（秒），与 tick() 的 now 使用同一时钟。
};

// 从获取定位和地图开始，依次进行探索、观察、接近，最终到达或报告搜索结果。
enum class State {
    WaitingForPose,     // 定位无效或调用方未提供新鲜位姿，输出零速度。
    WaitingForMap,      // 当前车位超出地图，或车身覆盖区尚不能安全通行。
    Exploring,         // 正沿路径前往前沿或补扫观察点。
    Scanning,          // 在观察点转一周，给传感器采集不同方向的机会。
    ApproachingTarget, // 已确认目标，正驶向可停车且能看见目标的位置。
    Arrived,           // 停在目标旁并朝向目标，本次任务结束。
    NotFound,          // 当前没有新的可达观察点，且尚未确认目标。
    TargetUnreachable  // 已确认目标，但当前找不到接近路线或可用的观察点。
};

const char* stateName(State state);

struct NavigationConfig {
    double robot_clearance{0.05};      // 车身外接圆半径加预留间隙，单位为米。
    double coverage_spacing{0.95};    // 判断补扫区域是否已从附近观察过的距离，单位为米。
    double approach_min{0.40};        // 距目标的最小停车距离，单位为米。
    double approach_max{0.50};        // 距目标的最大停车距离，单位为米。
    double max_linear{0.22};          // 路径跟踪的最大前进速度，单位为 m/s。
    double max_angular{0.9};          // 路径跟踪的最大转向速度，单位为 rad/s。
    double scan_angular{0.65};        // 观察点原地转动的角速度，单位为 rad/s。
    double detection_confidence{0.65}; // 参与目标确认的最低置信度。
    double detection_radius{0.25};   // 新观测可与当前候选合并的最大位置偏差，单位为米。
    double detection_max_age{0.5};    // 检测的有效时间和相邻观测最大间隔，单位为秒。
    int confirmation_frames{3};      // 确认目标所需的时间戳不同且位置一致的观测数。
    bool external_observation{};     // 到达探索点后交给上层完成停车、扫描和取快照。
};

// 每个控制周期推进一次任务。地图由外部持续更新，其生命周期必须覆盖 Mission。
class Mission {
public:
    explicit Mission(const OccupancyGrid& map, NavigationConfig config = {});
    // 输入当前时间、新鲜位姿及可选检测，返回本控制周期的速度指令。
    // 定位缺失或过期时，调用方应传 std::nullopt，让程序停车等待定位恢复。
    Velocity tick(double now, std::optional<Pose2> pose,
                  std::optional<Detection> detection = std::nullopt);
    State state() const { return state_; }
    const std::vector<Cell>& path() const { return path_; }
    std::optional<Point2> target() const { return target_; }
    std::optional<Cell> goal() const { return goal_; }
    void recordObservation(Pose2 pose);
    bool setTarget(Point2 position);

private:
    void observe(double now, const Detection& detection);
    void refreshCosts();
    void clearPlan();
    bool installPlan(Cell start, Cell goal, bool approach);
    bool choosePlan(Cell start);
    Velocity follow(Pose2 pose);
    Velocity scan(Pose2 pose);
    bool motionAllowed(Pose2 pose, Velocity command) const;

    const OccupancyGrid& map_;
    NavigationConfig config_;
    // 可通行栅格的缓存，地图分类版本变化时才重算车体留距。
    std::optional<CostGrid> costs_;
    std::size_t cost_revision_{};
    State state_{State::WaitingForMap};
    std::vector<Cell> path_;       // A* 的原始逐格路线，用于检查整条路线是否被阻断。
    std::vector<Cell> waypoints_;  // 保留能安全直连的关键格，供车辆依次跟踪。
    std::vector<Cell> scanned_;    // 已完成原地观察的格子，供下次选点避开重复扫描。
    std::size_t next_waypoint_{};
    std::optional<Cell> goal_;
    bool approach_{};
    bool scanning_{};
    double scan_yaw_{}, scan_progress_{};  // 上次采样的朝向和累计转角，单位为弧度。
    std::optional<Point2> target_;        // 已确认的固定目标。
    Point2 candidate_;                    // 尚在确认中的目标坐标，取有效观测的均值。
    std::optional<double> last_detection_;
    int detection_count_{};
    // 记录最近一次无可达目标的搜索条件，避免每个控制周期重复搜索同一张地图。
    std::optional<Cell> failed_start_;
    std::size_t failed_revision_{};
    bool failed_with_target_{};
};

}  // namespace slamcar
