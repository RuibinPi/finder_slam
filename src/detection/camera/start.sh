#!/bin/bash

source /opt/ros/jazzy/setup.bash

exec ros2 run usb_cam usb_cam_node_exe --ros-args \
    -p video_device:=/dev/video3 \
    -p image_width:=640 \
    -p image_height:=480 \
    -p framerate:=30.0 \
    -p pixel_format:=yuyv \
    -p brightness:=-1 \
    -p frame_id:=camera_optical_frame