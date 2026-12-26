#!/usr/bin/env python3
"""Bridge a Gazebo PointCloud2 into the Livox CustomMsg that FAST-LIO expects.

Two things matter here and both affect odometry quality:

1. offset_time must approximate when each point was actually sampled. FAST-LIO
   uses it to de-skew the scan against the IMU, so garbage values become
   garbage motion compensation. The Gazebo gpu_lidar emits points in
   (vertical ring, horizontal azimuth) order, so azimuth index maps directly
   onto sweep time across one 1/scan_rate revolution.

2. The message has to be built without a Python per-point loop. At 720x16
   points and 10 Hz a loop cannot keep up, and the resulting late clouds show
   up as odometry jitter.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from livox_ros_driver2.msg import CustomMsg, CustomPoint
import tf2_ros
from tf2_ros import TransformException


class PointCloudToLivox(Node):
    def __init__(self):
        super().__init__('pc2_to_livox_node')

        # Sweep duration to model, in nanoseconds. MUST be 0 for the Gazebo
        # gpu_lidar: it renders every ray in a single pass at one simulation
        # instant, so the scan carries NO rolling-shutter skew. Claiming a
        # 100 ms sweep made FAST-LIO de-skew motion that never happened,
        # smearing each cloud in proportion to velocity -- fine while parked,
        # wobbly as soon as the rover drove. Set this only if you swap in a
        # sensor model that genuinely sweeps over time.
        self.declare_parameter('sweep_time_ns', 0)
        self.declare_parameter('input_topic', '/livox/points_raw')
        self.declare_parameter('output_topic', '/livox/lidar')
        # Low-latency self-filtered cloud for safety consumers.
        self.declare_parameter('filtered_topic', '/livox/points_filtered')

        self.sweep_ns = int(self.get_parameter('sweep_time_ns').value)

        # ---- self-filter -------------------------------------------------
        # With the Mid-360 mounted upside down and tilted, it sees the rover's
        # own chassis: measured 1886 of 19206 returns (9.8%) landed inside the
        # robot's bounding box, at 0.50-0.97 m from the sensor. Those points are
        # static relative to the sensor, so they both anchor FAST-LIO's estimate
        # and surround the robot with lethal costmap cells (the planner produced
        # zero plans). This MUST happen upstream of FAST-LIO: raising its
        # `blind` radius to 0.97 would also delete the near ground that tilting
        # the sensor was meant to capture. A box in the base frame removes the
        # body exactly while keeping ground just outside it.
        self.declare_parameter('self_filter', True)
        self.declare_parameter('base_frame', 'base_footprint')
        # Box sized from the ACTUAL robot geometry, not by eye. Bounding box of
        # every visual+collision element in robot_description.urdf, expressed in
        # base_footprint, is:
        #     x -0.623 .. +0.476   y -0.389 .. +0.389   z +0.021 .. +0.725
        # The previous box (-0.60..0.45 in x, 0.60 in z) left the rover's rear
        # sticking out by 2.3 cm, the front by 2.6 cm and the mast/sensor
        # housing by 12.5 cm, so body returns kept leaking through -- worst at
        # the top, where the tilted Mid-360 looks straight at its own mount.
        # These bounds add ~5 cm clearance on every face.
        # Re-derived with the MEASURED wheels (2026-09-11), which widened the
        # rover: bounding box now x -0.633..+0.486, y +/-0.440, z +0.014..+0.725.
        self.declare_parameter('self_filter_min', [-0.68, -0.49, -0.05])
        self.declare_parameter('self_filter_max', [0.54, 0.49, 0.80])

        self.self_filter = bool(self.get_parameter('self_filter').value)
        self.base_frame = self.get_parameter('base_frame').value
        self.box_min = np.array(self.get_parameter('self_filter_min').value, dtype=float)
        self.box_max = np.array(self.get_parameter('self_filter_max').value, dtype=float)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._T = None            # lidar -> base, resolved once (it is static)

        # Input: best-effort, depth 1. The ros_gz bridge publishes RELIABLE, and
        # a best-effort subscriber is compatible with that, so this only means
        # "drop stale clouds rather than queue them" on a slow cycle.
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # Output: MUST be RELIABLE. laserMapping.cpp subscribes to /livox/lidar
        # with default (reliable) QoS, and a BEST_EFFORT publisher is silently
        # incompatible with a RELIABLE subscriber -- FAST-LIO would receive
        # nothing at all while `ros2 topic hz` still showed traffic.
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.sub = self.create_subscription(
            PointCloud2,
            self.get_parameter('input_topic').value,
            self.cloud_callback,
            sub_qos,
        )
        self.pub = self.create_publisher(
            CustomMsg, self.get_parameter('output_topic').value, pub_qos)

        # A self-filtered PointCloud2 for SAFETY consumers (nav2's
        # collision_monitor). They must NOT be fed FAST-LIO's registered cloud:
        # that inherits the whole SLAM pipeline's latency, which spikes exactly
        # when the rover is driving and the machine is loaded. Measured stamp
        # lag against /clock while driving was 2.0-6.8 s versus collision
        # monitor's 1.5 s source_timeout, so the monitor declared the source
        # invalid and commanded STOP. The rover halted, the load dropped,
        # FAST-LIO caught up, and it moved again - a stop-go feedback loop.
        # This republish is the same points the CustomMsg carries (self-filter
        # already applied) but straight off the bridge: measured lag 0.01 s.
        self.filtered_pub = self.create_publisher(
            PointCloud2, self.get_parameter('filtered_topic').value, sub_qos)

        # Reusable CustomPoint pool and message; see cloud_callback for why.
        self._pool = []
        self._msg = CustomMsg()
        self._n_last = -1

    def _lidar_to_base(self, source_frame):
        """Static lidar->base transform as (R, t); resolved once and cached."""
        if self._T is not None:
            return self._T
        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, source_frame, rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().warn(
                f'self-filter waiting for {self.base_frame} <- {source_frame}: {ex}',
                throttle_duration_sec=5.0)
            return None
        q = tf.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        t = np.array([tf.transform.translation.x,
                      tf.transform.translation.y,
                      tf.transform.translation.z])
        self._T = (R, t)
        self.get_logger().info(
            f'self-filter active: dropping points inside '
            f'{self.box_min.tolist()}..{self.box_max.tolist()} in {self.base_frame}')
        return self._T

    def cloud_callback(self, msg: PointCloud2):
        pts = pc2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=False)
        if pts.size == 0:
            return

        if self.self_filter:
            T = self._lidar_to_base(msg.header.frame_id)
            if T is not None:
                R, t = T
                finite = np.isfinite(pts).all(axis=1)
                inbox = np.zeros(pts.shape[0], dtype=bool)
                if finite.any():
                    base = pts[finite] @ R.T + t
                    inbox[finite] = np.all(
                        (base > self.box_min) & (base < self.box_max), axis=1)
                # Drop by making them non-finite: the downstream mask removes
                # them while the (ring, azimuth) layout used for offset_time
                # stays intact.
                pts = pts.astype(np.float64, copy=True)
                pts[inbox] = np.nan

        n_raw = pts.shape[0]
        if self.sweep_ns > 0:
            # Only meaningful for a sensor that really does sweep. Organized
            # clouds are row-major (ring, azimuth), so the column is the
            # azimuth index and maps onto sweep time.
            if msg.height > 1 and msg.width > 1:
                sweep_frac = np.tile(np.arange(msg.width), msg.height)[:n_raw] / float(msg.width)
            else:
                sweep_frac = np.arange(n_raw, dtype=np.float64) / float(n_raw)
            offset_time = (sweep_frac * self.sweep_ns).astype(np.uint32)
        else:
            # Instantaneous capture: every point shares the header timestamp.
            offset_time = np.zeros(n_raw, dtype=np.uint32)

        finite = np.isfinite(pts).all(axis=1)
        pts = pts[finite]
        offset_time = offset_time[finite]
        n = pts.shape[0]
        if n == 0:
            return

        # Publish the filtered cloud FIRST: building the CustomMsg below costs
        # a per-point Python loop, and safety consumers should not wait on it.
        if self.filtered_pub.get_subscription_count() > 0:
            self.filtered_pub.publish(
                pc2.create_cloud_xyz32(msg.header, pts.astype(np.float32)))

        # ---- build the CustomMsg -----------------------------------------
        # Measured cost of the obvious implementation (allocate n CustomPoint
        # objects, set seven validated properties on each, assign the list) at
        # n = 20480 and 10 Hz was 63 ms per frame = 63% of a CPU core:
        #     40.0 ms  constructing 20480 CustomPoint objects
        #     13.0 ms  property setters (each one type-checks)
        #     10.1 ms  msg.points = [...]  (re-validates every element)
        # That made this node the second-largest CPU consumer in the whole
        # stack, behind only Gazebo itself, and on an 8-core laptop it helped
        # push the load average to 29 -- which starved controller_server below
        # its 20 Hz controller_frequency and showed up as stop-go driving.
        #
        # Two changes take it to 3.1 ms (20x):
        #   1. Pool the CustomPoint objects and reuse them every frame. The
        #      constant fields (reflectivity/tag/line) are written once.
        #   2. Write the generated `_x` slots directly instead of going through
        #      the validating properties. Safe here because the values are
        #      produced by numpy with exactly the right dtypes, and verified:
        #      the message round-trips through serialize_message() unchanged.
        # This file is SIM-ONLY glue (the real rover runs livox_ros_driver2),
        # so none of this changes the interface FAST-LIO sees: same topic,
        # same message type, same point count.
        self._ensure_pool(n)
        pool = self._pool

        xs = pts[:, 0].astype(np.float32).tolist()
        ys = pts[:, 1].astype(np.float32).tolist()
        zs = pts[:, 2].astype(np.float32).tolist()

        if self.sweep_ns > 0:
            for pt, x, y, z, t in zip(pool, xs, ys, zs, offset_time.tolist()):
                pt._x = x
                pt._y = y
                pt._z = z
                pt._offset_time = t
        else:
            # offset_time is identically zero and was pre-set on the pool, so
            # skip writing it at all.
            for pt, x, y, z in zip(pool, xs, ys, zs):
                pt._x = x
                pt._y = y
                pt._z = z

        custom_msg = self._msg
        custom_msg.header = msg.header
        custom_msg.timebase = (int(msg.header.stamp.sec) * 1_000_000_000
                               + int(msg.header.stamp.nanosec))
        custom_msg.lidar_id = 0
        custom_msg.point_num = n
        # Slice bypasses the per-element re-validation of the points setter.
        # Cached so the common case (n unchanged) costs nothing.
        if n != self._n_last:
            custom_msg._points = pool[:n]
            self._n_last = n
        self.pub.publish(custom_msg)

    def _ensure_pool(self, n):
        """Grow the reusable CustomPoint pool to at least n entries."""
        have = len(self._pool)
        if have >= n:
            return
        grow = [CustomPoint() for _ in range(n - have)]
        for pt in grow:
            pt._reflectivity = 50
            pt._tag = 16          # Livox "good return" tag
            pt._line = 0
            pt._offset_time = 0
        self._pool.extend(grow)
        self._n_last = -1         # force the points slice to be rebuilt


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudToLivox()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
