#!/usr/bin/env python3
"""Relay FAST-LIO's odometry for Nav2, ADDING the velocity it leaves out.

    /Odometry (FAST-LIO: pose only, twist all zero) -> /odometry/local (pose + twist)

Used with ekf:=false: FAST-LIO alone provides the pose, and Nav2
(bt_navigator, controller_server, velocity_smoother) keeps reading
/odometry/local exactly as it does when the EKF publishes it.

WHY THE TWIST IS COMPUTED HERE
------------------------------
laserMapping.cpp fills the pose and leaves twist at zero. Relaying that as-is
told Nav2 the rover never moves. Regulated Pure Pursuit limits every command
to (measured speed + max_accel * dt), so with "measured" stuck at zero a spot
turn was capped at 0.8 rad/s^2 * 0.05 s = 0.04 rad/s for good: the rover
crawled round, the progress checker gave up after 15 s and recoveries started
(found 2026-10-15). Its lookahead is speed-scaled too and sat at the minimum.

The twist is the body-frame (child_frame_id) velocity from consecutive poses,
exponentially smoothed - FAST-LIO poses arrive at ~10 Hz with a few mm of
scan-to-scan noise.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OdomRelay(Node):
    def __init__(self):
        super().__init__('odom_relay')
        src = self.declare_parameter('input', '/Odometry').value
        dst = self.declare_parameter('output', '/odometry/local').value
        # Weight of the newest difference (1.0 = no smoothing).
        self.alpha = float(self.declare_parameter('twist_smoothing', 0.5).value)
        # A gap longer than this (dropped scans, restart) resets the estimate.
        self.max_dt = float(self.declare_parameter('max_dt', 0.5).value)
        self.pub = self.create_publisher(Odometry, dst, 20)
        self.create_subscription(Odometry, src, self.on_odom, 20)
        self.prev = None            # (t, x, y, yaw)
        self.v = [0.0, 0.0, 0.0]    # body vx, vy, wz
        self.get_logger().info(f'relaying {src} -> {dst}, with velocity from the pose')

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        yaw = yaw_of(q)
        if self.prev is not None:
            dt = t - self.prev[0]
            if 1e-4 < dt <= self.max_dt:
                dx, dy = p.x - self.prev[1], p.y - self.prev[2]
                dyaw = math.atan2(math.sin(yaw - self.prev[3]), math.cos(yaw - self.prev[3]))
                # world displacement -> body frame at the mid-step heading
                ym = self.prev[3] + 0.5 * dyaw
                c, s = math.cos(ym), math.sin(ym)
                raw = ((c * dx + s * dy) / dt, (-s * dx + c * dy) / dt, dyaw / dt)
                a = self.alpha
                self.v = [a * r + (1.0 - a) * v for r, v in zip(raw, self.v)]
            elif dt > self.max_dt:
                self.v = [0.0, 0.0, 0.0]
        self.prev = (t, p.x, p.y, yaw)

        out = msg
        out.twist.twist.linear.x, out.twist.twist.linear.y = self.v[0], self.v[1]
        out.twist.twist.angular.z = self.v[2]
        cov = [0.0] * 36
        cov[0] = cov[7] = 4e-3      # (m/s)^2
        cov[35] = 4e-3              # (rad/s)^2
        for i in (14, 21, 28):
            cov[i] = 1e6            # z, roll, pitch rates: not estimated
        out.twist.covariance = cov
        self.pub.publish(out)


def main():
    rclpy.init()
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
