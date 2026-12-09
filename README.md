# finder_slam
A slam project with Shuhua Luo and Qinyang  Deng in the Space Detection class.

开源项目放在thirdparty文件夹下，以submodeule形式加入。src下主要放ros2模块。

启动命令：
终端一：启动相机
cd ~/finder_slam_ws/src/SLAM/camera
./start.sh


终端二：启动 IMU
cd ~/finder_slam_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch finder_imu imu.launch.py


终端三启动 DM-VIO

source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"

calib_dir="$HOME/finder_slam_ws/kalibr_results/dmvio_input"
OVERRIDE_LAUNCH_PROCESS_OUTPUT=both \
ros2 launch dmvio_ros2 dmvio.launch.py \
  calib:="$calib_dir/camera.txt" \
  imu_calib:="$calib_dir/camchain.yaml" \
  settings_file:="$calib_dir/settings.yaml" \
  timeshift:=0.004473644867059477 \
  gui:=true mode:=1 preset:=1 \
  experiment_root:="$HOME/experiment"

终端三启动 DM-VIO(nogui)

source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"

calib_dir="$HOME/finder_slam_ws/kalibr_results/dmvio_input"
OVERRIDE_LAUNCH_PROCESS_OUTPUT=both \
ros2 launch dmvio_ros2 dmvio.launch.py \
  calib:="$calib_dir/camera.txt" \
  imu_calib:="$calib_dir/camchain.yaml" \
  settings_file:="$calib_dir/settings.yaml" \
  timeshift:=0.004473644867059477 \
  gui:=false mode:=1 preset:=1 \
  experiment_root:="$HOME/experiment"

DM-VIO 的标准输出和错误输出会同时显示在终端并写入 `launch.log`。日志目录以启动时
`All log files can be found below ...` 提示的路径为准，默认位于 `~/.ros/log/` 下。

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