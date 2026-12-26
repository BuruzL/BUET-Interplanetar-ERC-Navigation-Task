#!/usr/bin/env python3
"""Draw AprilTag detections onto the camera image as a ROS topic.

Publishes /apriltag/image_annotated - the camera frame with each detection's
quad outlined, its first corner marked (so orientation is visible), and its id
printed. View it with:

    ros2 run rqt_image_view rqt_image_view /apriltag/image_annotated

or add an Image display on that topic in RViz.

Deliberately has no OpenCV dependency - cv2 is not installed here - so the
drawing is done directly on the numpy buffer. The detection message carries the
four `corners` in pixel coordinates, which is all that is needed.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from apriltag_msgs.msg import AprilTagDetectionArray

# 3x5 bitmap digits, so the tag id can be drawn without a font library.
DIGITS = {
    '0': ("111", "101", "101", "101", "111"),
    '1': ("010", "110", "010", "010", "111"),
    '2': ("111", "001", "111", "100", "111"),
    '3': ("111", "001", "111", "001", "111"),
    '4': ("101", "101", "111", "001", "001"),
    '5': ("111", "100", "111", "001", "111"),
    '6': ("111", "100", "111", "101", "111"),
    '7': ("111", "001", "010", "010", "010"),
    '8': ("111", "101", "111", "101", "111"),
    '9': ("111", "101", "111", "001", "111"),
}


def line(img, p0, p1, colour, width=2):
    x0, y0 = int(p0[0]), int(p0[1])
    x1, y1 = int(p1[0]), int(p1[1])
    n = max(abs(x1 - x0), abs(y1 - y0), 1)
    for i in range(n + 1):
        x = int(round(x0 + (x1 - x0) * i / n))
        y = int(round(y0 + (y1 - y0) * i / n))
        img[max(0, y - width):y + width, max(0, x - width):x + width] = colour


def text(img, s, x, y, colour, scale=3):
    cx = x
    for ch in s:
        pat = DIGITS.get(ch)
        if pat:
            for r, row in enumerate(pat):
                for c, bit in enumerate(row):
                    if bit == '1':
                        yy, xx = y + r * scale, cx + c * scale
                        img[max(0, yy):yy + scale, max(0, xx):xx + scale] = colour
        cx += 4 * scale


class Overlay(Node):
    def __init__(s):
        super().__init__('apriltag_overlay')
        s.declare_parameter('image_topic', '/zed2i/zed_node/rgb/color/rect/image')
        s.declare_parameter('detections_topic', '/detections')
        s.declare_parameter('out_topic', '/apriltag/image_annotated')
        g = s.get_parameter
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        s.img = None
        s.dets = []
        s.create_subscription(Image, g('image_topic').value, s.on_img, qos)
        s.create_subscription(AprilTagDetectionArray, g('detections_topic').value,
                              s.on_det, 10)
        s.pub = s.create_publisher(Image, g('out_topic').value, qos)
        s.seen = 0
        s.create_timer(2.0, s.report)

    def on_img(s, m):
        s.img = m

    def on_det(s, m):
        s.dets = list(m.detections)
        s.seen += len(m.detections)
        s.draw()

    def draw(s):
        if s.img is None:
            return
        m = s.img
        ch = m.step // m.width
        a = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, ch)
        rgb = np.ascontiguousarray(a[:, :, :3]) if ch >= 3 else \
            np.repeat(a[:, :, :1], 3, axis=2)
        rgb = rgb.copy()
        GREEN, RED, YELLOW = (40, 255, 40), (255, 60, 60), (255, 255, 40)
        for d in s.dets:
            c = [(p.x, p.y) for p in d.corners]
            for i in range(4):
                line(rgb, c[i], c[(i + 1) % 4], GREEN, 2)
            # corner 0 marked, so the tag's orientation is visible
            line(rgb, c[0], c[0], RED, 5)
            cx, cy = d.centre.x, d.centre.y
            text(rgb, str(int(d.id)), int(cx) - 10, int(cy) - 8, YELLOW, 3)
        out = Image()
        out.header = m.header
        out.height, out.width = m.height, m.width
        out.encoding = 'rgb8'
        out.step = m.width * 3
        out.is_bigendian = 0
        out.data = rgb.tobytes()
        s.pub.publish(out)

    def report(s):
        s.get_logger().info(
            f'{len(s.dets)} tag(s) in the current frame, {s.seen} total; '
            f'ids {[int(d.id) for d in s.dets]}', throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    n = Overlay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
