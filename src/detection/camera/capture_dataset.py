#!/usr/bin/env python3
"""Save periodic JPEG snapshots from the ROS 2 camera."""

from datetime import datetime
from itertools import count
import math
from pathlib import Path
import sys
import time
from zoneinfo import ZoneInfo

# Jazzy's APT cv_bridge and OpenCV use Ubuntu's NumPy ABI.
system_packages = "/usr/lib/python3/dist-packages"
if system_packages in sys.path:
    sys.path.remove(system_packages)
    sys.path.insert(0, system_packages)

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def create_session_directory():
    root = Path.home() / "yolo_dataset" / "images" / "raw"
    root.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S")
    for sequence in count():
        name = stamp if sequence == 0 else f"{stamp}_{sequence:02d}"
        directory = root / name
        try:
            directory.mkdir()
        except FileExistsError:
            continue
        return directory


class ImageCapture(Node):
    def __init__(self):
        super().__init__("image_capture")
        self.declare_parameter("interval_sec", 1.0)
        self.interval = float(self.get_parameter("interval_sec").value)
        if not math.isfinite(self.interval) or self.interval <= 0:
            raise ValueError("interval_sec must be a finite positive number")

        self.output_dir = create_session_directory()
        self.bridge = CvBridge()
        self.last_save_time = None
        self.count = 0
        self.subscription = self.create_subscription(
            Image, "/image_raw", self.image_callback, qos_profile_sensor_data
        )
        self.get_logger().info(f"Image capture started. Interval: {self.interval:g} s")
        self.get_logger().info(f"Saving images to: {self.output_dir}")

    def image_callback(self, message):
        now = time.monotonic()
        if self.last_save_time is not None and now - self.last_save_time < self.interval:
            return

        if (message.width, message.height) != (640, 480):
            self.get_logger().error(
                f"Expected 640x480, received {message.width}x{message.height}",
                throttle_duration_sec=5.0,
            )
            return

        path = self.output_dir / f"frame_{self.count:06d}.jpg"
        pending = self.output_dir / ".frame_pending.jpg"
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            if not cv2.imwrite(str(pending), image, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                raise OSError(f"OpenCV could not write {pending}")
            pending.replace(path)
        except (CvBridgeError, cv2.error, OSError) as error:
            pending.unlink(missing_ok=True)
            self.get_logger().error(f"Could not save image: {error}", throttle_duration_sec=5.0)
            return

        self.last_save_time = now
        self.count += 1
        self.get_logger().info(f"Saved {path.name}")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ImageCapture()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
