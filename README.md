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

在 Orange Pi 6 上分别打开终端，按相机、IMU、DM-VIO 的顺序启动。三个终端使用相同的 ROS 2 域。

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
OVERRIDE_LAUNCH_PROCESS_OUTPUT=both ros2 launch dmvio_ros2 dmvio.launch.py \
  calib:="$calib_dir/camera.txt" \
  imu_calib:="$calib_dir/camchain.yaml" \
  settings_file:="$calib_dir/settings.yaml" \
  image_topic:=/image_raw imu_topic:=/imu/data_raw \
  timeshift:=0.004473644867059477 \
  gui:=false mode:=1 preset:=1 \
  experiment_root:="$HOME/experiment"
```

通过 SSH 运行时使用 `gui:=false`。在板子的图形桌面上需要 Pangolin 窗口时，可改为 `gui:=true`。这里的 `timeshift` 来自当前相机–IMU 标定，更换标定文件时应使用对应的时间偏移。

DM-VIO 的标准输出和错误输出会同时显示在终端并写入 `launch.log`。日志目录以启动时
`All log files can be found below ...` 提示的路径为准，默认位于 `~/.ros/log/` 下。

### 终端 4 · 规划与控制（可选）

补齐 `slam_car_ros` 依赖的 `grid.cpp`、`navigation.cpp`、`simulation.cpp` 和对应头文件并完成编译后，可启动规划与控制预览。

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"
ros2 launch slam_car_ros live_mapping.launch.py \
  pose_topic:=/metric_pose cloud_topic:=/dmvio/map_points rviz:=false
```
