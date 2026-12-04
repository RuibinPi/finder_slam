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


终端三：启动dmvio-ROS2
source /opt/ros/jazzy/setup.bash
source "$HOME/finder_slam_ws/install/setup.bash"

calib_dir="$HOME/finder_slam_ws/kalibr_results/dmvio_input"
ros2 launch dmvio_ros2 dmvio.launch.py \
  calib:="$calib_dir/camera.txt" \
  imu_calib:="$calib_dir/camchain.yaml" \
  settings_file:="$calib_dir/settings.yaml" \
  timeshift:=0.00529317472334094 \
  gui:=true mode:=1 preset:=1 \
  experiment_root:="$HOME/experiment"