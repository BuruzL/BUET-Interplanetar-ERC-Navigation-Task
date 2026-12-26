#!/usr/bin/env python3
"""lazy_throttle -- rate-limited copies of heavy topics, for viewing over Wi-Fi.

    ros2 run rover_bringup lazy_throttle.py --ros-args -p topics:="[
        '/cloud_registered|/foxglove/lidar/scan|2.0|sensor_msgs/msg/PointCloud2']"

Each entry is  'input|output|max_hz|type'. For every entry:
  * LAZY: the input is subscribed only while something subscribes to the
    output (foxglove_bridge does, only while a Foxglove panel shows it). So an
    unwatched camera is not JPEG-encoded and an unwatched cloud not copied.
  * RAW: messages are passed on as serialized bytes, never deserialized, so a
    1 MB cloud costs a memcpy, not a Python decode.
  * BEST EFFORT, depth 1 on both sides: never back-pressures the source
    (the rover's publishers must not care whether anyone watches).
"""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                 reliability=ReliabilityPolicy.BEST_EFFORT)


def _msg_type(name):
    pkg, _, typ = name.split("/")
    return getattr(__import__(f"{pkg}.msg", fromlist=[typ]), typ)


class Stream:
    def __init__(self, node, spec):
        src, dst, hz, typ = [s.strip() for s in spec.split("|")]
        self.node, self.src, self.dst = node, src, dst
        self.period = 1.0 / float(hz)
        self.type = _msg_type(typ)
        self.pub = node.create_publisher(self.type, dst, QOS)
        self.sub = None
        self.last = 0.0

    def _on_msg(self, data):
        now = time.monotonic()
        if now - self.last >= self.period:
            self.last = now
            self.pub.publish(data)             # serialized bytes, as received

    def update(self):
        watched = self.pub.get_subscription_count() > 0
        if watched and self.sub is None:
            self.sub = self.node.create_subscription(self.type, self.src, self._on_msg, QOS,
                                                     raw=True)
            self.node.get_logger().info(f"{self.dst} watched -> subscribing {self.src}")
        elif not watched and self.sub is not None:
            self.node.destroy_subscription(self.sub)
            self.sub = None
            self.node.get_logger().info(f"{self.dst} unwatched -> released {self.src}")


class LazyThrottle(Node):
    def __init__(self):
        super().__init__("lazy_throttle")
        specs = self.declare_parameter("topics", [""]).value
        self.streams = [Stream(self, s) for s in specs if s]
        for s in self.streams:
            self.get_logger().info(f"{s.src} -> {s.dst} at <= {1.0 / s.period:g} Hz (lazy)")
        self.create_timer(1.0, lambda: [s.update() for s in self.streams])


def main():
    rclpy.init()
    node = LazyThrottle()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
