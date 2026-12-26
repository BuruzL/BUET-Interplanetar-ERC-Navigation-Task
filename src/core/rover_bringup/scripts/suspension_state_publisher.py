#!/usr/bin/env python3
"""Publish the passive rocker suspension joints so TF can be completed.

WHY THIS EXISTS
---------------
left_suspension_joint and right_suspension_joint are revolute and sit between
base_link and every wheel module. ros2_control only declares the eight
drivetrain joints, so nothing publishes a position for these two - and without
them robot_state_publisher cannot complete the chain and ALL EIGHT wheel and
mount links disappear from TF. The wheels simply do not render, while fixed
frames like livox_frame still resolve, which makes it look like a
visualisation problem rather than a missing joint state.

On the real rover the rocker is passive and unsensed, so zero is the only
honest value: the wheels appear in the right place and the only thing lost is
the true rocker deflection, which no sensor measures anyway.

WHY NOT joint_state_publisher
-----------------------------
It publishes on `joint_states` and subscribes to every entry in `source_list`,
so `source_list: ['joint_states']` makes it subscribe to its own output. And
with no source it publishes EVERY movable joint in the URDF, including the
eight drivetrain joints, which then fight joint_state_broadcaster for the same
topic. Publishing exactly the two joints nobody else owns avoids both traps.

robot_state_publisher keeps a running map of joint positions and updates it
from any JointState message, so two publishers on /joint_states is fine as
long as they do not overlap - which is the whole point of naming the joints
explicitly here.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class SuspensionStatePublisher(Node):
    def __init__(self):
        super().__init__("suspension_state_publisher")
        self.declare_parameter(
            "joints", ["left_suspension_joint", "right_suspension_joint"])
        self.declare_parameter("positions", [0.0, 0.0])
        self.declare_parameter("rate", 20.0)

        self.joints = list(self.get_parameter("joints").value)
        pos = list(self.get_parameter("positions").value)
        if len(pos) != len(self.joints):
            self.get_logger().warn(
                f"{len(pos)} positions for {len(self.joints)} joints; padding with zeros")
            pos = (pos + [0.0] * len(self.joints))[:len(self.joints)]
        self.positions = pos

        rate = float(self.get_parameter("rate").value)
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(1.0 / max(rate, 1.0), self.tick)
        self.get_logger().info(
            f"publishing {self.joints} at {self.positions} rad, {rate:.0f} Hz")

    def tick(self):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = self.joints
        m.position = self.positions
        # velocity and effort left empty: robot_state_publisher only needs
        # position, and publishing zeros would claim a measurement that does
        # not exist.
        self.pub.publish(m)


def main():
    rclpy.init()
    node = SuspensionStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
