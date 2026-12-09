# ROS 2 寻路与 DM-VIO 建图联调

本说明用于 Ubuntu 24.04 和 ROS 2 Jazzy，适用于虚拟机和车载计算板。完整课程工程的主 README 另有 Windows 二维窗口、串口和实车轮速演示的说明。

## 先选运行模式

| 模式 | 启动命令 | 验证内容 |
| --- | --- | --- |
| 原有纯模拟 | `ros2 launch slam_car_ros demo.launch.py` | 用内置场景演示探索、发现目标和停靠。 |
| 模拟话题联调 | `ros2 launch slam_car_ros live_mapping.launch.py mock_inputs:=true` | 用模拟节点发布位姿和点云，验证实时建图节点能从 ROS 2 话题接收数据、匹配时间戳、画地图和规划探索路线。 |
| 真实 DM-VIO 联调 | `ros2 launch slam_car_ros live_mapping.launch.py` | 接收队友实时发布的数据，或回放录包。 |

暂时没有接对应传感器时，选**模拟话题联调**。切换模式前，在启动旧模式的终端按 `Ctrl+C`。

## 在虚拟机里编译

共享源码位于 `/mnt/hgfs/slam_car_cpp`，编译产物放在 Ubuntu 本地的 `~/ros2_ws`。在 Ubuntu 终端依次执行：

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws
cd ~/ros2_ws
colcon build --base-paths /mnt/hgfs/slam_car_cpp/ros2 --packages-select slam_car_ros
source install/setup.bash
```

看到 `1 package finished` 后就可以启动。源码更新后重新运行 `colcon build`。在新终端启动本包时，也要加载 Jazzy 和工作区的 `setup.bash`。

### 合并到队友的 ROS 2 工作区

把完整的 `slam_car_ros` 目录放到队友工作区的 `src` 下。包的 `core/src` 包含建图、寻路和仿真源码，`core/include/slamcar` 包含对应头文件。然后在工作区根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select slam_car_ros
source install/setup.bash
```

## 跑一次模拟话题联调

```bash
ros2 launch slam_car_ros live_mapping.launch.py mock_inputs:=true
```

`mock_dmvio` 节点约每秒发 25 帧位姿、5 帧点云。每帧点云和对应位姿使用同一个采集时间戳。建图节点发布的速度预览会推动虚拟小车，模拟节点再根据新位置发下一帧扫描。

终端出现 `Integrated first time-matched point cloud`，表示实时建图节点已经将第一帧匹配好的扫描用于建图。RViz 里蓝线是当前路线，绿线是根据位姿绘制的轨迹，箭头表示车头方向。用 `ros2 topic list` 查看话题，用下面的命令查看预览速度。

```bash
ros2 topic echo /slam_car_live/cmd_vel_preview
```

## 接真实 DM-VIO 和点云

| 数据 | 默认话题 | 消息类型 |
| --- | --- | --- |
| DM-VIO 位姿 | `/metric_pose` | `geometry_msgs/msg/PoseStamped` |
| 单次扫描点云 | `/dmvio/map_points` | `sensor_msgs/msg/PointCloud2` |

默认话题与队友当前的输出匹配。如果以后更名，可以用启动参数指定实际话题。

```bash
ros2 launch slam_car_ros live_mapping.launch.py \
  pose_topic:=/robot/vio_pose cloud_topic:=/lidar/points
```

- 位姿和点云使用米制。默认世界坐标系为 `dmvio_world`，Z 轴朝上。程序把位姿的平面位置作为车体中心。
- 点云已在 `dmvio_world` 下时，程序直接使用它的世界坐标。点云在传感器自身坐标系下时，追加 `sensor_frame:=实际的点云坐标系名`。这个模式采用传感器和位姿坐标系**原点重合、轴向一致**的近似。存在明显安装偏移或轴向差异时，需要先用外参换算。
- 建图按扫描时间匹配位姿，只保留扫描原点上下各 **0.10 米**的点。二维地图默认覆盖世界原点附近 **10 米 × 10 米**，每格 **0.05 米**。
- 回放数据时，运行 `live_mapping.launch.py` 时加 `use_sim_time:=true`，再从另一个终端执行 `ros2 bag play <录包路径> --clock`。从头重播时，重新启动建图节点以清空地图和位姿历史。

实时建图模式的速度只发布到 `/slam_car_live/cmd_vel_preview`。位姿或扫描过期时，预览速度归零。真实输入下的目标确认、停靠和底盘控制在后续联调。

## 常见现象

| 现象 | 怎么检查 |
| --- | --- |
| `waiting_for_pose` | 用 `ros2 topic info /metric_pose` 检查发布者。若有发布者，再确认话题名、`header.frame_id` 和时间戳。 |
| `waiting_for_point_cloud` | 用 `ros2 topic info /dmvio/map_points` 检查发布者，再确认 `header.frame_id` 和两路消息是否使用同一时钟。 |
| RViz 报 GLSL 错误，地图无法显示 | 在启动命令前加 `QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1`，让虚拟机尝试软件渲染。加 `rviz:=false` 可以只查看话题和终端日志。 |
