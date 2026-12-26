#!/usr/bin/env python3
"""tag_view -- a small JPEG feed of the tag detector's annotated image, for Foxglove.

    /aruco_tracker/debug (sensor_msgs/Image, 854x480, tags outlined + axes)
      -> /foxglove/tag_view/compressed (sensor_msgs/CompressedImage, JPEG)

LAZY: the input is subscribed only while something watches the output (the
Foxglove bridge, while a panel shows it) - and aruco_opencv only renders its
debug image while it has a subscriber. So when nobody looks, this costs nothing.
Downscaled to `width` px, at most `max_hz`, JPEG `quality`: a few tens of KB/s.
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                 reliability=ReliabilityPolicy.BEST_EFFORT)
CHANNELS = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}


class TagView(Node):
    def __init__(self):
        super().__init__("tag_view")
        p = self.declare_parameter
        self.src = p("input_topic", "/aruco_tracker/debug").value
        self.width = int(p("width", 424).value)
        self.period = 1.0 / float(p("max_hz", 5.0).value)
        self.quality = int(p("jpeg_quality", 60).value)
        self.pub = self.create_publisher(CompressedImage,
                                         p("output_topic", "/foxglove/tag_view/compressed").value, QOS)
        self.sub = None
        self.last = 0.0
        self.create_timer(1.0, self.update)

    def update(self):
        watched = self.pub.get_subscription_count() > 0
        if watched and self.sub is None:
            self.sub = self.create_subscription(Image, self.src, self.on_image, QOS)
            self.get_logger().info(f"watched -> subscribing {self.src}")
        elif not watched and self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
            self.get_logger().info(f"unwatched -> released {self.src}")

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last < self.period:
            return
        ch = CHANNELS.get(msg.encoding)
        if ch is None:
            self.get_logger().warn(f"unsupported encoding {msg.encoding}", throttle_duration_sec=10)
            return
        self.last = now
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
        img = img.reshape(msg.height, msg.width, ch) if ch > 1 else img.reshape(msg.height, msg.width)
        if msg.encoding.startswith("rgb"):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR if ch == 3 else cv2.COLOR_RGBA2BGR)
        elif ch == 4:
            img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
        h = int(round(msg.height * self.width / msg.width))
        img = cv2.resize(img, (self.width, h), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header
        out.format = "jpeg"
        out.data = jpg.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = TagView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
