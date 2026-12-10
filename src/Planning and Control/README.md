# ROS 2 停车扫描与分段探索

ROS 2 包名为 `slam_car_step_scan`。把本目录放入任意 Jazzy 工作区的 `src` 即可单独编译。建图、A* 和运动模型所需的 C++ 源码都在包内。

## 合并到队友的工作区

将完整的 `slam_car_step_scan` 目录解压到队友工作区的 `src/`。确认 `src/slam_car_step_scan/package.xml` 和 `src/slam_car_step_scan/CMakeLists.txt` 都能直接读取，`core/`、`src/`、`launch/`、`config/` 和 `tests/` 也应随包一起复制。在队友的工作区根目录运行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
colcon list --paths src/slam_car_step_scan
rosdep install --from-paths src/slam_car_step_scan --ignore-src --rosdistro jazzy -y
colcon build --packages-select slam_car_step_scan --event-handlers console_direct+
source install/setup.bash
ros2 pkg prefix slam_car_step_scan
```

`rosdep` 用于补齐系统依赖，首次使用需按 ROS 2 安装说明初始化。`colcon list` 应先列出 `slam_car_step_scan`。构建成功后可以先用 `ros2 launch slam_car_step_scan demo.launch.py` 预演，再启动下面的真实数据入口。

## 运行流程

1. 收到有效位姿后先给零速，再开始原地转圈。根据 `/metric_pose` 的车头角度累计转过约 360°。
2. 转完给零速，等约 0.35 秒让车停稳。使用时间戳不早于转圈结束的一条最新累计点云。如果没有新快照，车辆保持零速并等待，默认 6 秒超时。
3. 直接从世界坐标系点云中选 `-0.10 m ≤ Z ≤ +0.10 m` 的点，投影到 5 厘米的二维格子。每次用这条累计点云替换障碍层。
4. 使用已知可通行区和车体留距，选下一个探索点并用 A* 寻路。沿整段路径移动时使用冻结的二维地图，点云不参与建图。到达路线终点后重新停车扫描。

## 在本机虚拟机里编译和预演

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --base-paths /mnt/hgfs/slam_car_cpp/ros2 --packages-select slam_car_step_scan
source install/setup.bash
ros2 launch slam_car_step_scan demo.launch.py
```

预演会发布独立的模拟位姿、累计点云和可信空地图，RViz 显示新包的地图、路径和位姿轨迹。正常情况下，日志依次显示 `scanning`、`stopping_after_scan`、`waiting_for_snapshot`、`planning` 和 `following`。走到下一个探索点后再次显示 `scanning`。用 `ros2 topic echo /slam_car_step_scan/snapshot_count --qos-durability transient_local` 可观察地图快照次数。RViz 在 VMware 中遇到渲染问题时，可以给启动命令加前缀 `QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1`，也可用 `rviz:=false` 进行终端联调。

核心测试可以在编译后运行 `colcon test --packages-select slam_car_step_scan`，再用 `colcon test-result --verbose` 查看是否通过。

## 调整小车速度和扫描参数

默认参数在 [`config/defaults.yaml`](config/defaults.yaml) 中，写在 `slam_car_step_scan` 的 `ros__parameters` 下。速度和时间参数请保留小数写法，例如 `6.0`。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `max_linear` | `0.14` m/s | 沿规划路径行驶的最高前进速度。比如改为 `0.10`，上限就是 10 cm/s。 |
| `scan_angular` | `0.55` rad/s | 停车后原地转一圈的角速度，取值大于 0 且不超过 `0.90` rad/s。比如改为 `0.40`，理想情况下转一圈约需 16 秒。 |
| `settle_seconds` | `0.35` 秒 | 原地扫描前及扫描结束后的零速等待时间。 |
| `observation_timeout` | `25.0` 秒 | 一次原地旋转的超时。降低 `scan_angular` 时，要给 `6.28 / scan_angular` 算出的理论旋转时间留出余量。 |
| `snapshot_timeout` | `6.0` 秒 | 转完并停稳后，等待有效点云快照的最长时间。 |
| `robot_clearance` | `0.15` m | 路径规划预留的车身外接半径和额外间隙之和。 |

`scan_angular` 控制原地扫描。沿路径行驶时的转向上限由 [`core/include/slamcar/navigation.hpp`](core/include/slamcar/navigation.hpp) 中的 `max_angular` 控制，默认 `0.90` rad/s。目前调整这个转向上限需要改 C++ 并重新编译。

### 用单独的 YAML 调参

在工作区根目录复制默认文件。若源码位于 VMware 共享目录，将命令中的 `src/slam_car_step_scan` 换成实际源码路径。

```bash
cp src/slam_car_step_scan/config/defaults.yaml ~/slam_car_motion.yaml
```

打开 `~/slam_car_motion.yaml`，保留其余参数，只修改要调整的两行。例如将前进速度上限降到 `0.10 m/s`，把扫描转速降到 `0.40 rad/s` 后，文件内容如下。

```yaml
slam_car_step_scan:
  ros__parameters:
    max_linear: 0.10
    scan_angular: 0.40
    robot_clearance: 0.15
    settle_seconds: 0.35
    observation_timeout: 25.0
    snapshot_timeout: 6.0
```

保存后按 `Ctrl+C` 停掉上一次启动，再通过 `params_file` 加载。节点启动时读取这些参数，这种方式无需重新编译。

```bash
ros2 launch slam_car_step_scan step_scan.launch.py params_file:="$HOME/slam_car_motion.yaml"
```

在另一个已加载 ROS 2 环境的终端里，可以核对实际加载的数值。

```bash
ros2 param get /slam_car_step_scan max_linear
ros2 param get /slam_car_step_scan scan_angular
```

如果要让 `demo.launch.py` 预演也使用新的默认值，修改源码里的 `config/defaults.yaml`，用前面的 `colcon build` 命令更新工作区安装目录，然后重新启动预演。

## 接入队友的数据

```bash
ros2 launch slam_car_step_scan step_scan.launch.py
```

| 接口 | 默认值 |
| --- | --- |
| 车体位姿 `PoseStamped` | `/metric_pose` |
| 累计点云 `PointCloud2` | `/dmvio/map_points` |
| 已确认的三维目标点 `PointStamped` | `/target_point` |
| 投影后的目标点 `PointStamped` | `/slam_car_step_scan/target_2d` |
| 可通行区 `OccupancyGrid` | `/slam_car_step_scan/free_map` |
| 速度预览 `Twist` | `/slam_car_step_scan/cmd_vel_preview` |
| 输入的世界坐标系 | `dmvio_world` |

如果可通行地图从另一个话题发布，追加 `free_map_topic:=实际话题`。占据图应为轴对齐的二维地图，使用同一个世界坐标系，建议用可靠、Transient Local 的发布 QoS。值 `0` 代表已知空地，`-1` 代表未知，值大于等于 `50` 代表占据。行驶过程中收到的新可通行图也留到下一次停车后再采用。

在边界已事先实地核实的矩形测试区，可通过 `params_file:=你的参数文件.yaml` 设置 `known_free_bounds`。例如，在参数文件的 `slam_car_step_scan.ros__parameters` 下配置 `known_free_bounds: [xmin, ymin, xmax, ymax]`，四个值换成实际的世界坐标数字。区域外仍为未知，点云投影的障碍覆盖矩形内的空地假设。缺少两种空地来源时，初始扫描结束并发布障碍图，状态停在 `waiting_for_free_map`。

位姿和点云应使用同一时钟。录包联调还需要同步的 `/metric_pose`。使用包回放时可设置 `use_sim_time:=true` 并发布 `/clock`，录制时间与消息头时间明显错位时应先统一时间基准。

实车使用已验证的 STM32 ROS 2 串口桥，可在真实启动命令后加 `command_topic:=/cmd_vel`。启动前确认车身周围有原地旋转的空间，并先用速度预览和 RViz 完成场地核对。

### 接入 YOLO 的目标点

识别端应将**已确认目标的一个三维代表点**转换到 `dmvio_world` 坐标系，以米为单位发布到 `/target_point`，类型为 `geometry_msgs/msg/PointStamped`。填入 `header.frame_id`、检测时间和 `point.x`、`point.y`、`point.z`。启动时可以用 `target_topic:=其他话题` 覆盖订阅名称。

节点保留本次任务收到的第一个有效目标，将 `(x, y, z)` 投影为 `(x, y, 0)`。障碍层的 ±0.10 米高度筛选仅用于地图点云。扫描中收到目标会继续完成本轮扫描和取图。探索行驶中收到目标会停车，使用当前冻结的地图优先规划到目标附近的可通行停车点。若当前还找不到接近路线，会继续探索可达区域。到达停车点并朝向目标后，状态为 `arrived`。

启动识别节点后，用下面的命令核对接口和投影结果。模拟入口使用隔离的输入话题 `/slam_car_step_scan/mock/target_point`，可以单独向它发布测试点。

```bash
ros2 topic type /target_point
ros2 topic echo /slam_car_step_scan/target_2d --qos-durability transient_local
```
