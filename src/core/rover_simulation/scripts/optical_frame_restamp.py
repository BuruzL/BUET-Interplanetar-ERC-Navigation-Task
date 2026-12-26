#!/usr/bin/env python3
"""Restamp the simulated ZED image with the OPTICAL frame. Sim-only glue.

WHY THIS IS NEEDED
------------------
apriltag_ros computes a tag's pose in the camera OPTICAL convention - Z
forward, X right, Y down - and publishes it into TF as a child of whatever
frame_id the incoming image carries. That is correct behaviour, and the real
ZED cooperates: zed-ros2-wrapper stamps its images with
`zed2i_left_camera_frame_optical`.

Gazebo does not. The rgbd_camera sensor has a single <gz_frame_id>, and it must
stay `zed2i_left_camera_frame` (X forward) because that is genuinely the frame
the gz POINT CLOUD is emitted in - stamping the cloud optical rotated it 90 deg
and put every point to the rover's right, which was a real bug earlier in this
project.

So the image inherits an X-forward frame id while its tag poses are computed
Z-forward, and the two silently disagree by 90 degrees. Measured symptom: a tag
9.04 m directly AHEAD of the rover appeared in TF at xyz = (-0.75, +0.14,
+9.50) relative to base_footprint - i.e. 9.5 m straight UP. The ranges were
right to within 5%, so nothing looked broken; the localiser simply produced a
confident pose that put the rover at the far end of the arena facing backwards.

Republishing just the image and its camera_info under the optical frame fixes
it without touching the cloud. This node does not exist on the real rover.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image


class Restamp(Node):
    def __init__(s):
        super().__init__('optical_frame_restamp')
        s.declare_parameter('in_image', '/zed2i/zed_node/rgb/color/rect/image')
        s.declare_parameter('in_info', '/zed2i/zed_node/rgb/color/rect/camera_info')
        s.declare_parameter('out_image', '/sim/zed2i/optical/image_rect')
        s.declare_parameter('out_info', '/sim/zed2i/optical/camera_info')
        s.declare_parameter('optical_frame', 'zed2i_left_camera_frame_optical')
        g = s.get_parameter
        s.frame = g('optical_frame').value

        # Subscribe BEST_EFFORT (drop stale frames), but PUBLISH RELIABLE.
        # apriltag_ros subscribes with the default reliable profile, and a
        # BEST_EFFORT publisher is silently incompatible with it - the detector
        # receives nothing at all while `ros2 topic hz` still shows traffic.
        # Exactly the same trap as the Livox bridge earlier in this project.
        sub_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        pub_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
        s.pi = s.create_publisher(Image, g('out_image').value, pub_qos)
        s.pc = s.create_publisher(CameraInfo, g('out_info').value, pub_qos)
        s.create_subscription(Image, g('in_image').value, s.on_img, sub_qos)
        s.create_subscription(CameraInfo, g('in_info').value, s.on_info, sub_qos)
        s.n = 0
        s.get_logger().info(
            f"restamping {g('in_image').value} -> {g('out_image').value} "
            f"as frame '{s.frame}'")

    def on_img(s, m):
        m.header.frame_id = s.frame
        s.pi.publish(m)
        s.n += 1
        if s.n % 200 == 1:
            s.get_logger().info(f'restamped {s.n} images', throttle_duration_sec=30.0)

    def on_info(s, m):
        m.header.frame_id = s.frame
        s.pc.publish(m)


def main(args=None):
    rclpy.init(args=args)
    n = Restamp()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
