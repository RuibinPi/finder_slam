#!/usr/bin/env python3
"""Detect an object and select the DM-VIO points hosted by its camera frame."""

from array import array
from collections import OrderedDict
from pathlib import Path
from threading import Lock
from time import monotonic

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header

from yolo import Yolo11, select_target_points


PIXEL_FIELDS = ("x", "y", "z", "u", "v")


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def read_keyframe_points(cloud):
    fields = [(field.name, field.offset, field.datatype, field.count) for field in cloud.fields]
    expected = [(name, 4 * index, PointField.FLOAT32, 1) for index, name in enumerate(PIXEL_FIELDS)]
    if (fields != expected or cloud.height != 1 or cloud.point_step != 20
            or cloud.row_step != cloud.width * 20 or len(cloud.data) != cloud.row_step):
        raise ValueError("Unexpected dmvio/keyframe_points layout, expected packed float32 xyzuv")
    return np.frombuffer(cloud.data, dtype=">f4" if cloud.is_bigendian else "<f4").reshape(-1, 5)


def target_cloud(header, points):
    payload = array("B")
    payload.frombytes(np.asarray(points, dtype="<f4").tobytes())
    return PointCloud2(
        header=header, height=1, width=len(points), is_dense=True,
        fields=[
            PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
            for index, name in enumerate(PIXEL_FIELDS[:3])
        ],
        point_step=12, row_step=len(payload), data=payload,
    )


class TargetNode(Node):
    def __init__(self):
        super().__init__("finder_target")
        model = self.declare_parameter("model_path", str(Path(__file__).with_name("best.onnx"))).value
        image_topic = self.declare_parameter("image_topic", "/dmvio/keyframe_image").value
        keyframe_topic = self.declare_parameter("keyframe_topic", "/dmvio/keyframe_points").value
        output_topic = self.declare_parameter("target_topic", "/target_point").value
        debug_topic = self.declare_parameter("debug_topic", "/finder_target/image").value
        self.label = self.declare_parameter("label", "target").value
        self.image_limit = self.declare_parameter("image_cache_frames", 72).value
        self.max_frame_age = self.declare_parameter("max_frame_age_sec", 3.0).value
        self.minimum_points = self.declare_parameter("min_target_points", 3).value
        rate = self.declare_parameter("max_inference_hz", 8.0).value
        threads = self.declare_parameter("inference_threads", 2).value
        confidence = self.declare_parameter("confidence", 0.5).value
        nms_iou = self.declare_parameter("nms_iou", 0.45).value
        if (self.image_limit < 1 or self.minimum_points < 1 or threads < 1
                or not (0 < rate <= 60 and 0 < self.max_frame_age < float("inf"))
                or not (0 < confidence < 1 and 0 < nms_iou < 1)):
            raise ValueError("Invalid cache, rate, timeout, inference or detection parameter")

        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.detector = Yolo11(Path(model).expanduser(), threads, confidence, nms_iou)
        self.lock = Lock()
        self.images = OrderedDict()
        self.clouds = OrderedDict()
        self.last_matched = -1
        self.epoch = 0
        self.valid_until = 0.0
        self.valid_frame = ""
        self.target_publisher = self.create_publisher(PointCloud2, output_topic, 1)
        self.debug_publisher = self.create_publisher(Image, debug_topic, qos_profile_sensor_data)
        self.create_subscription(Image, image_topic, self.on_image, QoSProfile(depth=8))
        self.create_subscription(PointCloud2, keyframe_topic, self.on_cloud, QoSProfile(depth=16))
        self.inference_group = MutuallyExclusiveCallbackGroup()
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.process, callback_group=self.inference_group, clock=self.steady_clock)
        self.create_timer(0.1, self.expire_output, clock=self.steady_clock)
        self.get_logger().info(f"YOLO11n {model}, images {image_topic}, keyframes {keyframe_topic}, target {output_topic}")

    def on_image(self, image):
        with self.lock:
            self.images[stamp_ns(image)] = (monotonic(), image)
            while len(self.images) > self.image_limit:
                self.images.popitem(last=False)

    def on_cloud(self, cloud):
        stamp = stamp_ns(cloud)
        with self.lock:
            if not cloud.width and not stamp:
                self.epoch += 1
                self.clouds.clear()
                self.last_matched = -1
                self.clear_output()
            elif cloud.width and stamp > self.last_matched:
                self.clouds[stamp] = cloud
                if len(self.clouds) > 24:
                    del self.clouds[min(self.clouds)]

    def clear_output(self):
        if self.valid_frame:
            header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.valid_frame)
            self.target_publisher.publish(target_cloud(header, ()))
        self.valid_until = 0.0
        self.valid_frame = ""

    def expire_output(self):
        with self.lock:
            if self.valid_frame and monotonic() >= self.valid_until:
                self.clear_output()

    def process(self):
        with self.lock:
            now = monotonic()
            matches = self.clouds.keys() & self.images.keys()
            stamp = max((key for key in matches if now - self.images[key][0] <= self.max_frame_age), default=-1)
            if stamp < 0:
                return
            cloud = self.clouds[stamp]
            received_at, image = self.images[stamp]
            self.last_matched = stamp
            self.clouds = OrderedDict((key, value) for key, value in self.clouds.items() if key > stamp)
            self.images = OrderedDict((key, value) for key, value in self.images.items() if key > stamp)
            epoch = self.epoch

        try:
            bgr = self.bridge.imgmsg_to_cv2(image, "bgr8")
            boxes = self.detector.detect(bgr)
            points = select_target_points(read_keyframe_points(cloud), boxes, self.minimum_points)
        except (CvBridgeError, cv2.error, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return

        with self.lock:
            if epoch != self.epoch or monotonic() - received_at > self.max_frame_age:
                return
            self.target_publisher.publish(target_cloud(cloud.header, points))
            self.valid_frame = cloud.header.frame_id if len(points) else ""
            self.valid_until = received_at + self.max_frame_age

        if self.debug_publisher.get_subscription_count():
            annotated = bgr.copy()
            for left, top, right, bottom, confidence in boxes:
                corner = (int(left), int(top))
                cv2.rectangle(annotated, corner, (int(right), int(bottom)), (0, 255, 0), 2)
                cv2.putText(annotated, f"{self.label} {confidence:.2f}", corner,
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            output = self.bridge.cv2_to_imgmsg(annotated, "bgr8")
            output.header = image.header
            self.debug_publisher.publish(output)


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=2)
    node = None
    try:
        node = TargetNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
