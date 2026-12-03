#!/bin/bash

source /opt/ros/jazzy/setup.bash || exit 1

usb_cam_prefix="$HOME/third_party/usb_cam_ws/install"
usb_cam_node="$usb_cam_prefix/lib/usb_cam/usb_cam_node_exe"
if [[ ! -x "$usb_cam_node" ]]; then
    printf 'Patched usb_cam executable is missing: %s\n' "$usb_cam_node" >&2
    exit 1
fi
source "$usb_cam_prefix/local_setup.bash" || exit 1

exec "$usb_cam_node" --ros-args \
    -p video_device:=/dev/video3 \
    -p image_width:=640 \
    -p image_height:=480 \
    -p framerate:=30.0 \
    -p pixel_format:=yuyv \
    -p brightness:=-1 \
    -p frame_id:=camera_optical_frame