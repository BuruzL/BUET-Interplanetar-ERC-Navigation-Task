#!/usr/bin/env python3
"""Voxel-downsample FAST-LIO's deskewed body-frame cloud for FastDEM.

FastDEM has no downsampling parameter of its own, and /cloud_registered_body is
FAST-LIO's FULL undistorted cloud (publish_frame_body uses feats_undistort, not
the filter_size_surf-downsampled set). Integrating many points that all land in
the same map cell costs time without improving the estimate, so this reduces the
cloud to roughly one point per map cell before integration.

Input is already motion-compensated and expressed in base_footprint, so the
downstream elevation map is driven by odom -> base_footprint only, never by the
loop-closure-corrected map frame.

Self filter: the Mid-360 is mounted upside down and looks down past the
chassis, so it returns the rover's own wheel modules and rocker arms (measured
x -0.5..+0.15 m, |y| <= 0.45 m, z -0.1..0.3 m in base_footprint). Those points
became steps/slopes in FastDEM and the rover appeared as an obstacle in its own
Nav2 costmap. Every point inside the rover's footprint box is dropped here,
before FastDEM - FAST-LIO itself still uses the full cloud.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2


class CloudDownsample(Node):
    def __init__(self):
        super().__init__('cloud_downsample')
        self.declare_parameter('input_topic', '/cloud_registered_body')
        self.declare_parameter('output_topic', '/fastdem/input_cloud')
        # Match FastDEM's map resolution: one representative point per cell.
        self.declare_parameter('voxel_size', 0.1)
        # Rover self filter, in the cloud's frame (base_footprint). The box is
        # the full footprint: axles at x +0.373 / -0.520, wheel outer faces at
        # y +-0.41, plus margin; and the whole column from just below the wheel
        # contact up past the lidar (1.2 m), because many chassis returns sit
        # only ~6 cm above contact level. The ground under the rover is hidden
        # by the body anyway, and the costmap clears the footprint itself.
        self.declare_parameter('self_filter', True)
        self.declare_parameter('self_box_min', [-0.80, -0.50, -0.15])
        self.declare_parameter('self_box_max', [0.55, 0.50, 1.20])

        self.voxel = float(self.get_parameter('voxel_size').value)
        self.self_filter = bool(self.get_parameter('self_filter').value)
        self.box_min = np.array(self.get_parameter('self_box_min').value, dtype=np.float32)
        self.box_max = np.array(self.get_parameter('self_box_max').value, dtype=np.float32)
        self.removed = 0
        self.seen = 0

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        self.pub = self.create_publisher(
            PointCloud2, self.get_parameter('output_topic').value, qos)
        self.sub = self.create_subscription(
            PointCloud2, self.get_parameter('input_topic').value, self.cb, qos)
        self.get_logger().info(
            f"downsampling {self.get_parameter('input_topic').value} -> "
            f"{self.get_parameter('output_topic').value} at {self.voxel:.3f} m")
        if self.self_filter:
            self.get_logger().info(
                f"self filter ON: dropping points inside {self.box_min.round(2).tolist()} .. "
                f"{self.box_max.round(2).tolist()} (m, {'base_footprint'})")
            self.create_timer(30.0, self._report)

    def _report(self):
        if self.seen:
            self.get_logger().info(
                f"self filter: dropped {100.0 * self.removed / self.seen:.1f}% of points "
                f"(rover body) in the last 30 s")
        self.removed = self.seen = 0

    def cb(self, msg):
        pts = pc2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if pts.size == 0:
            return
        pts = pts[np.isfinite(pts).all(axis=1)]
        if pts.shape[0] == 0:
            return
        if self.self_filter:
            inside = np.all((pts >= self.box_min) & (pts <= self.box_max), axis=1)
            self.seen += pts.shape[0]
            self.removed += int(inside.sum())
            pts = pts[~inside]
            if pts.shape[0] == 0:
                return

        # Keep the centroid of each occupied voxel. np.unique on the voxel index
        # keeps this vectorised; a per-point Python loop cannot hold 10 Hz.
        keys = np.floor(pts / self.voxel).astype(np.int64)
        _, inv = np.unique(keys, axis=0, return_inverse=True)
        n = inv.max() + 1
        sums = np.zeros((n, 3), dtype=np.float64)
        np.add.at(sums, inv, pts)
        counts = np.bincount(inv, minlength=n).reshape(-1, 1)
        out = (sums / counts).astype(np.float32)

        self.pub.publish(pc2.create_cloud_xyz32(msg.header, out))


def main(args=None):
    rclpy.init(args=args)
    node = CloudDownsample()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
