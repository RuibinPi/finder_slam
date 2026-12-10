# YOLO11n 目标点云

`finder_target` 订阅 `/dmvio/keyframe_image` 和 `/dmvio/keyframe_points`，仅在找到相同原图时间戳的一对关键帧图像和点云后执行检测。DM-VIO 订阅 `/image_raw`。板端默认用 2 个 CPU 线程运行 ONNX Runtime，模型由提供的 `best.pt` 导出，输入为 416×416。权重内部单类名为 `asam`，项目的 `classes.txt` 使用 `target`，调试图默认显示后者。

## 板端安装

将此目录放到 Orange Pi 的 `~/finder_slam_ws/src/detection`。系统需要 ROS 2 Jazzy、`ros-jazzy-cv-bridge`、`python3-opencv`，以及 `python3-pip` 或 `python3-venv`。在尚未接入关键帧接口的 wrapper 工作区应用补丁，再编译 wrapper。

```bash
cd ~/finder_slam_ws
git -C src/dmvio_wrapper apply --check "$PWD/src/detection/dmvio-keyframe-points.patch"
git -C src/dmvio_wrapper apply "$PWD/src/detection/dmvio-keyframe-points.patch"
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/dmvio_wrapper --packages-select dmvio_ros2 \
  --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DDMVIO_BUILD="$PWD/third_party/dm-vio/build"
./src/detection/setup_runtime.sh
```

安装脚本优先使用随模块准备的 `arm64-wheels/`，其中包含 Python 3.12 ARM64 的 ONNX Runtime 及其依赖。也可用 `./src/detection/setup_runtime.sh /path/to/wheels` 指定其他离线目录。运行环境使用板上的 ROS、OpenCV 和 cv_bridge，检测专用虚拟环境固定 NumPy 1.x 以匹配 OpenCV 的 ABI。部署时一并带上原始 `best.pt`，日常运行加载 `best.onnx`。

## 板端实机联调

在 Orange Pi 上分别打开终端，使用相同的 `ROS_DOMAIN_ID`。先启动相机和 IMU，再启动 DM-VIO、目标检测和规划控制预览。

### 终端 1 · USB 相机

```bash
"$HOME/finder_slam_ws/src/SLAM/camera/start.sh"
```

脚本使用板上修正过时间戳的 `usb_cam`，默认从 `/dev/video3` 采集 640×480 图像并发布 `/image_raw`。

### 终端 2 · IMU

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 launch finder_imu imu.launch.py
```

默认使用 `/dev/ttyAMA3`，发布 `/imu/data_raw`。

### 终端 3 · DM-VIO

```bash
cd ~/finder_slam_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

calib_dir="$PWD/kalibr_results/dmvio_input"
timeshift=$(awk '$1 == "timeshift_cam_imu:" {print $2; exit}' "$calib_dir/camchain.yaml")
OVERRIDE_LAUNCH_PROCESS_OUTPUT=both ros2 launch dmvio_ros2 dmvio.launch.py \
  calib:="$calib_dir/camera.txt" \
  imu_calib:="$calib_dir/camchain.yaml" \
  settings_file:="$calib_dir/settings.yaml" \
  timeshift:="$timeshift" image_topic:=/image_raw imu_topic:=/imu/data_raw \
  gui:=false mode:=1 preset:=1 publish_keyframe_points:=true \
  experiment_root:="$HOME/experiment"
```

`publish_keyframe_points:=true` 同时启用关键帧图像和关键帧点云。累计地图默认发布。初始化时让相机与 IMU 一起在有纹理的场景中做小幅平移和转动。实机进入 VIO 后，`/system_status` 为 `2`，可以开始检查米制地图和目标点云。

### 终端 4 · YOLO 目标检测

```bash
cd ~/finder_slam_ws
./src/detection/run_target.sh
```

### 终端 5 · 规划与控制预览

首次部署或更新规划包后，在工作区执行一次构建。

```bash
cd ~/finder_slam_ws
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --base-paths src --packages-select slam_car_step_scan --executor sequential
```

启动停车扫描和分段探索。

```bash
cd ~/finder_slam_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch slam_car_step_scan step_scan.launch.py \
  pose_topic:=/metric_pose cloud_topic:=/dmvio/map_points \
  free_map_topic:=/slam_car_step_scan/free_map world_frame:=dmvio_world \
  command_topic:=/slam_car_step_scan/cmd_vel_preview use_sim_time:=false rviz:=false
```

此命令把速度发到预览话题。完整探索需要可信的可通行区，可以接同坐标系的 `OccupancyGrid`，或通过 `params_file` 加载实测的 `known_free_bounds`。缺少可通行区时，完成扫描后会进入 `waiting_for_free_map`。当前规划节点消费累计地图和位姿，`/target_point` 可在 RViz2 中单独查看。实车执行速度需要已验证的 STM32 底盘桥，接入方式见[规划模块说明](../Planning%20and%20Control/README.md)。

### 检查数据

在另一个加载了 Jazzy 和工作区环境的终端运行，可按需分别查看。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 topic hz /image_raw
ros2 topic hz /imu/data_raw
ros2 topic echo /system_status --qos-durability transient_local --once
ros2 topic echo /dmvio/map_points --qos-durability transient_local --once --field width
ros2 topic echo /target_point --field width
ros2 topic echo /slam_car_step_scan/state --qos-durability transient_local --once
ros2 topic echo /slam_car_step_scan/cmd_vel_preview
```

`hz` 和持续 `echo` 会一直运行，按 `Ctrl+C` 后再运行下一条。`/target_point` 的 `width` 大于 0 时才有可显示的目标三维点。需要录制目标点云时，在已加载环境的终端使用 `ros2 bag record --topics /target_point`。

## RViz2 同时查看累计地图和目标点云

在板子的图形桌面终端启动 RViz2。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
rviz2 -f dmvio_world
```

通过 NoMachine 使用板端桌面时，可用已配置的 Mesa 启动脚本启动 RViz2。

```bash
"$HOME/.local/bin/rviz2-nomachine" -f dmvio_world
```

1. 在 **Global Options** 中确认 **Fixed Frame** 为 `dmvio_world`。
2. 进入 **Add → By display type**，添加两次 **PointCloud2**。展开各自的 **Topic**，按下表配置。

| 显示 | Topic | Reliability Policy | Durability Policy | 显示样式示例 |
| --- | --- | --- | --- | --- |
| 累计地图 | `/dmvio/map_points` | Reliable | Transient Local | `Points`，2 像素，灰色 |
| 目标点云 | `/target_point` | Reliable | Volatile | `Spheres`，0.03 m，亮红色 |

两个显示都可将 **Color Transformer** 设为 `FlatColor`，用不同颜色区分，并将 **Decay Time** 设为 `0`，显示每个话题的最新快照。需要核对 YOLO 框时，再添加 **Image**，选择 `/finder_target/image` 和 **Best Effort**。完成后可用 **File → Save Config As** 保存布局。[RViz2 Jazzy 用户指南](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/RViz/RViz-User-Guide/RViz-User-Guide.html)

## 关键帧图像与点云

DM-VIO 在新关键帧加入并完成局部优化后，通过 `publishKeyframes()` 交出活动窗口里的关键帧，标记为 `final=false`。关键帧边缘化时，核心再通过同一回调交出该帧的最终点集，标记为 `final=true`。

wrapper 在 `../dmvio_wrapper/src/ROSOutputWrapper.cpp` 中重写此回调。它用点的像素坐标、逆深度和关键帧位姿计算米制世界坐标，再将像素坐标换算回原图。每条 `/dmvio/keyframe_points` 消息只包含一个关键帧的点，字段为 `x,y,z,u,v`，其中 `u,v` 是原图像素坐标。一次优化可分别发布多个关键帧的点，同一关键帧也可用**同一个原图时间戳**多次发布更新后的点云。

wrapper 从相机图像缓存中取出该关键帧的原图，通过 `/dmvio/keyframe_image` 转发。每张原图在有订阅者时随有效点云转发一次。原图和单关键帧点云均保留原始 `Image.header.stamp`，相机到 IMU 的 `timeshift` 供 VIO 运算使用。

## 目标检测与点云筛选

1. `target_node.py` 按完整的纳秒时间戳匹配关键帧原图和点云。推理前收到同一时间戳的多个点云版本时，使用最后收到的版本。多对同时就绪时，选择最新且未过期的一对。
2. 在一轮跟踪中，被选中的关键帧**最多执行一次 YOLO 推理**。推理开始时节点就记录已处理的时间戳，后续收到这帧的点云更新时会跳过。即使后续版本的框内点数从不足变为足够，也要等下一对关键帧图像和点云再输出新的检测结果。
3. `yolo.py` 将检测框换算到原图坐标，并用点的 `u,v` 筛选框内的有效三维点。每个框默认至少要有 3 个有效点。符合条件的点发布到 `/target_point`，同一个点落入多个框时只保留一次。没有符合条件的点时，发布空点云。

## 接口和控制边界

- `/dmvio/map_points` 是多个关键帧的累计地图，包含已边缘化的历史关键帧。字段为 `x,y,z,t`，其中 `t` 是相对消息时间的关键帧时间偏移。两个点云话题共享 DM-VIO 点源，关键帧点云保留用于检测框筛点的原图像素位置。
- `/target_point` 为 `sensor_msgs/msg/PointCloud2`，包含框内 `x,y,z`，坐标系是 `dmvio_world`。用 `/metric_pose` 的 IMU 位姿与目标点云计算相对位置时，需要考虑 IMU 到车体的外参。空点云代表没有足够的有效目标点或目标已过期，控制侧还应监控接收超时。
- 稀疏点云可能包含检测框内的背景，也可能因物体缺少纹理而没有足够的点。目标点只在 VIO 获得米制尺度且对应关键帧的三维点成熟后可用，通常滞后于 2D 检测。对于多个同类框，输出中包含各个满足最少点数的框内点。控制侧需要据任务选择目标并确认深度和空间一致性。
- 默认置信度为 `0.5`，每个框至少 3 个点，最多每秒推理 8 次。可通过 `--ros-args -p confidence:=0.4 -p min_target_points:=4` 覆盖参数。检测节点按主机收到关键帧图像后的时间计算新鲜度，默认上限为 3 秒，可用 `max_frame_age_sec` 调整。
