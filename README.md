# finder_slam
A slam project with Shuhua Luo and Qinyang  Deng in the Space Detection class.

开源项目放在thirdparty文件夹下，以submodeule形式加入。src下主要放ros2模块。

数据集录制：
source /opt/ros/jazzy/setup.bash
source ~/finder_slam_ws/install/setup.bash

mkdir -p ~/experiment/bags

ros2 bag record -s sqlite3 \
    -o ~/experiment/bags/vio_test_$(date +%Y%m%d_%H%M%S) \
    --topics /image_raw /imu/data_raw

回放：
ros2 bag play ~/experiment/bags/具体文件夹名称 \
    --rate 1.0

## 系统启动

在 Orange Pi 6 上分别打开终端，依次启动相机、IMU、DM-VIO 和目标检测。所有终端使用相同的 ROS 2 域。规划控制根据联调目的选择速度预览或实车模式。

RViz2 中同时显示累计地图和目标点云的设置见[检测模块说明](src/detection/README.md#rviz2-同时查看累计地图和目标点云)。

更新规划源码后，在启动规划节点前重新编译一次。

```bash
cd ~/finder_slam_ws
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --base-paths src --packages-select slam_car_step_scan --executor sequential
```

### 终端 1 · USB 相机

```bash
"$HOME/finder_slam_ws/src/SLAM/camera/start.sh"
```

该脚本启动修正了时间戳的 `usb_cam`，发布 `/image_raw`。

### 终端 2 · IMU

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 launch finder_imu imu.launch.py
```

IMU 发布 `/imu/data_raw`。

### 终端 3 · DM-VIO

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"

calib_dir="$HOME/finder_slam_ws/kalibr_results/dmvio_input"
timeshift=$(awk '$1 == "timeshift_cam_imu:" {print $2; exit}' "$calib_dir/camchain.yaml")
OVERRIDE_LAUNCH_PROCESS_OUTPUT=both ros2 launch dmvio_ros2 dmvio.launch.py \
  calib:="$calib_dir/camera.txt" \
  imu_calib:="$calib_dir/camchain.yaml" \
  settings_file:="$calib_dir/settings.yaml" \
  image_topic:=/image_raw imu_topic:=/imu/data_raw \
  timeshift:="$timeshift" \
  gui:=false mode:=1 preset:=1 publish_keyframe_points:=true \
  experiment_root:="$HOME/experiment"
```

通过 SSH 运行时使用 `gui:=false`。在板子的图形桌面上需要 Pangolin 窗口时，可改为 `gui:=true`。`timeshift` 从当前相机–IMU 标定读取。`publish_keyframe_points:=true` 为检测节点提供同一时间戳的关键帧原图和点云。

DM-VIO 的标准输出和错误输出会同时显示在终端并写入 `launch.log`。日志目录以启动时
`All log files can be found below ...` 提示的路径为准，默认位于 `~/.ros/log/` 下。

### 终端 4 · 目标检测

```bash
cd ~/finder_slam_ws
./src/detection/run_target.sh
```

`finder_target` 发布 `/target_point`。检查 DM-VIO 是否已进入 VIO 状态 `2`，并用 `width` 查看目标点云的点数。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 topic echo /system_status --qos-durability transient_local --once
ros2 topic echo /target_point --field width
```

### 终端 5 · 规划与控制实车模式

实车模式需要先按 STM32 固件的协议启动串口桥，使其打开 `/dev/ttyUSB0` 并订阅 `/cmd_vel`。可以用下面的命令检查 USB 串口和桥的订阅端点。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ls -l /dev/ttyUSB0 /dev/serial/by-id/
ros2 topic info /cmd_vel -v
```

确认串口桥已接通、VIO 位姿有效，且车身周围有原地扫描空间后，启动规划控制。这个命令将速度发布到实车话题 `/cmd_vel`，启动后小车会尝试原地扫描。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 launch slam_car_step_scan step_scan.launch.py \
  pose_topic:=/metric_pose cloud_topic:=/dmvio/map_points \
  target_topic:=/target_point free_map_topic:=/slam_car_step_scan/free_map \
  world_frame:=dmvio_world command_topic:=/cmd_vel use_sim_time:=false rviz:=false
```

分段探索还需要可信的可通行区。可提供 `/slam_car_step_scan/free_map`，或通过 `params_file` 加载实测的 `known_free_bounds`。参数格式见[规划与控制说明](src/Planning%20and%20Control/README.md)。

在另一个已加载 ROS 2 环境的终端检查当前阶段和速度。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 topic echo /slam_car_step_scan/state --qos-durability transient_local --once
ros2 topic info /cmd_vel -v
ros2 topic echo /cmd_vel --once
```

### 速度预览

只检查规划输出时，用下面的命令启动规划。串口桥接实车前可在此模式查看 `/slam_car_step_scan/cmd_vel_preview`。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 launch slam_car_step_scan step_scan.launch.py \
  pose_topic:=/metric_pose cloud_topic:=/dmvio/map_points \
  target_topic:=/target_point command_topic:=/slam_car_step_scan/cmd_vel_preview rviz:=false
```
