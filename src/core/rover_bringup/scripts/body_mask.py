#!/usr/bin/env python3
"""body_mask -- drop the rover's own body from ground segmentation's obstacles.

    /ground_segmentation/obstacle_points (base_footprint)
      -> /ground_segmentation/obstacle_points_masked  -> Nav2 ground consistency layer

FAST-LIO's self-filter box removes the rover body before mapping, but returns
from the wheels / rocker arms / rear structure just outside it (measured
2026-10-01: x -0.80..0.02, |y| up to 0.56, z 0.03..0.45 m, every scan, moving
with the rover) were classed as obstacles - ~1100 per 6 s INSIDE the Nav2
footprint, so the rover "stood in an obstacle" and goals aborted.

Only this Nav2 input is masked: FAST-LIO, SC-PGO and the saved maps are not
touched. Works on the raw point bytes (no decode), so every field is kept and
it costs almost nothing. Anything inside the box is hidden from Nav2 - keep the
box to the rover's real outline.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class BodyMask(Node):
    def __init__(self):
        super().__init__("body_mask")
        p = self.declare_parameter
        self.lo = np.array(p("box_min", [-0.83, -0.59, -0.20]).value, np.float32)
        self.hi = np.array(p("box_max", [0.58, 0.59, 1.00]).value, np.float32)
        self.pub = self.create_publisher(
            PointCloud2, p("output_topic", "/ground_segmentation/obstacle_points_masked").value, 5)
        self.create_subscription(
            PointCloud2, p("input_topic", "/ground_segmentation/obstacle_points").value,
            self.on_cloud, qos_profile_sensor_data)
        self.n_in = self.n_out = 0
        self.create_timer(30.0, self.report)
        self.get_logger().info(f"masking rover body {self.lo.tolist()} .. {self.hi.tolist()} m "
                               "(base_footprint) out of the Nav2 obstacles")

    def on_cloud(self, msg):
        off = {f.name: f.offset for f in msg.fields}
        n = msg.width * msg.height
        if n == 0 or not all(k in off for k in "xyz"):
            self.pub.publish(msg)
            return
        rows = np.frombuffer(msg.data, np.uint8).reshape(n, msg.point_step)
        xyz = np.stack([rows[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], 1)
        inside = np.all((xyz >= self.lo) & (xyz <= self.hi), axis=1)
        keep = rows[~inside]
        out = PointCloud2()
        out.header, out.fields = msg.header, msg.fields
        out.height, out.width = 1, len(keep)
        out.is_bigendian, out.point_step = msg.is_bigendian, msg.point_step
        out.row_step, out.is_dense = msg.point_step * len(keep), msg.is_dense
        out.data = keep.tobytes()
        self.pub.publish(out)
        self.n_in += n
        self.n_out += n - len(keep)

    def report(self):
        if self.n_in:
            self.get_logger().info(f"masked {self.n_out} of {self.n_in} obstacle points "
                                   f"({100.0 * self.n_out / self.n_in:.1f}%) as rover body (30 s)")
        self.n_in = self.n_out = 0


def main():
    rclpy.init()
    node = BodyMask()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
