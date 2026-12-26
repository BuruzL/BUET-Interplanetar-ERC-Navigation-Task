#!/usr/bin/env python3
"""Align the rover's odom frame to the ARCh arena frame using wall AprilTags.

WHY THIS EXISTS
---------------
FAST-LIO reports how far the rover has moved since it started. Its origin is
wherever the rover happened to be sitting at startup, so it cannot answer "am I
inside the Regolith Acquisition Zone?" - that question is asked in the
organisers' coordinates, which come from the schematic handed over at on-site
registration (rule 12.4.3).

Two errors stand between odom and the arena frame:
  * placement - a human lifts the rover into the start square by hand, so
    assume +/-10 cm and +/-5 deg
  * drift - accumulating over a 35 minute run

Heading error is the dangerous one: 5 deg over 10 m of driving is 0.87 m
sideways, in an arena 4 m wide. And the Berm Construction Zone is 0.7 m wide
while the rover is 0.824 m wide (outer wheel faces, measured), with rule 12.10.4 counting "only the berm
volume within the designated marked area". Dig perfectly, drift half a metre,
deposit outside the markers, score zero.

WHAT ONE DETECTION BUYS
-----------------------
A tag is a flat square of KNOWN size. Seen head on it looks square; seen at an
angle it looks like a trapezoid, and the amount of that skew fixes the viewing
angle. So a single tag gives position AND heading, where a plain landmark would
give only a bearing and need a second landmark for orientation.

Given a detection of tag i:
    T_arena_base = T_arena_tag(i) * inverse(T_cam_tag) * inverse(T_base_cam)
    T_arena_odom = T_arena_base * inverse(T_odom_base)

T_arena_odom is the answer, and in 2D it is just three numbers: an x offset, a
y offset, and a rotation. That is the whole of "aligning our map to the
drawing" - not point-cloud matching, and not a prior map.

TRANSFORM TREE OWNERSHIP
------------------------
This node publishes exactly one edge, arena -> <world_frame>, and nothing else
writes it. That discipline matters: early in this project FAST-LIO, the wheel
odometry and the EKF were all broadcasting odom -> base_footprint and the
result was unusable jitter.

Loop closure (SC-PGO) runs by default, Task 12 included, so world_frame is
"map": SC-PGO owns map -> odom and this node publishes arena -> map on top of
it. Use "odom" only with loop_closure:=false - publishing arena -> odom while
SC-PGO owns map -> odom would give odom two parents, which is invalid.
"""
import math
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

import tf2_ros
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

try:
    from apriltag_msgs.msg import AprilTagDetectionArray
    HAVE_APRILTAG_MSGS = True
except ImportError:                                     # pragma: no cover
    AprilTagDetectionArray = None
    HAVE_APRILTAG_MSGS = False


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def mat_from_xyzyaw(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def xyzyaw_from_mat(m):
    return float(m[0, 2]), float(m[1, 2]), math.atan2(m[1, 0], m[0, 0])


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class AprilTagLocalizer(Node):

    def __init__(s):
        super().__init__('apriltag_localizer')

        s.declare_parameter('tag_size', 0.20)
        s.declare_parameter('arena_frame', 'arena')
        s.declare_parameter('world_frame', 'odom')
        s.declare_parameter('base_frame', 'base_footprint')
        s.declare_parameter('tag_ids', [0])
        # Mode: 'startup' freezes the alignment once the rover starts moving
        # (design A - simple, removes placement error only). 'continuous' keeps
        # correcting (design B - also removes drift).
        s.declare_parameter('mode', 'continuous')
        s.declare_parameter('detections_topic', '/detections')
        # Frame name apriltag_ros publishes each tag as. We set these
        # explicitly via the detector's `tag.frames` list rather than relying
        # on its default naming, so there is exactly one convention.
        s.declare_parameter('tag_frame_prefix', 'tag_')
        # Rejection thresholds. A tag that is far away, or viewed edge-on, or
        # tiny in the image gives a confident but poor pose, and an unfiltered
        # bad fix teleports the rover's idea of itself mid-manoeuvre.
        s.declare_parameter('max_range', 4.0)
        s.declare_parameter('max_incidence_deg', 60.0)
        # The detector's own quality metrics, which beat any geometric proxy:
        #   hamming         = bit errors it had to correct. 0 means a clean
        #                     read; anything above 0 means the decoder repaired
        #                     the payload, and a repaired payload can be the
        #                     WRONG tag identifier - which yields a confident
        #                     pose relative to a tag that is somewhere else
        #                     entirely. Reject outright by default.
        #   decision_margin = how strongly the black/white classification
        #                     separated. Low values come from blur, glare or a
        #                     tag too small in frame.
        s.declare_parameter('max_hamming', 0)
        s.declare_parameter('min_decision_margin', 30.0)
        # Corrections are blended, not applied outright, so convergence takes
        # about a second instead of one frame.
        s.declare_parameter('blend', 0.25)
        # A correction larger than this must be confirmed by a second
        # consecutive detection before it is applied at all.
        s.declare_parameter('confirm_jump_m', 0.30)
        s.declare_parameter('min_detections_to_publish', 3)

        g = s.get_parameter
        s.arena_frame = g('arena_frame').value
        s.world_frame = g('world_frame').value
        s.base_frame = g('base_frame').value
        s.mode = g('mode').value
        s.tag_prefix = g('tag_frame_prefix').value
        s.max_range = float(g('max_range').value)
        s.max_inc = math.radians(float(g('max_incidence_deg').value))
        s.max_hamming = int(g('max_hamming').value)
        s.min_margin = float(g('min_decision_margin').value)
        s.blend = float(g('blend').value)
        s.confirm_jump = float(g('confirm_jump_m').value)
        s.min_dets = int(g('min_detections_to_publish').value)

        # tag_<id> -> [x, y, z, yaw_deg] in the arena frame, straight from the
        # schematic. Declared per id so the whole layout is one flat file that
        # can be retyped on the day without touching code.
        s.tags = {}
        for tid in list(g('tag_ids').value):
            s.declare_parameter(f'tag_{tid}', [0.0, 0.0, 0.0, 0.0])
            x, y, z, yaw = list(s.get_parameter(f'tag_{tid}').value)
            s.tags[int(tid)] = (float(x), float(y), float(z), math.radians(float(yaw)))
        if not s.tags:
            s.get_logger().error('no tag poses configured; nothing to align to')

        s.lock = threading.Lock()
        s.T = None                 # current arena <- world estimate, 3x3
        s.n_used = 0
        s.n_rejected = 0
        s.reasons = {}          # why detections were dropped, for diagnosis
        s.recent = set()        # tags that contributed since the last marker tick
        s.pending = None           # candidate for a large jump, awaiting confirm
        s.frozen = False

        s.buf = tf2_ros.Buffer()
        s.tl = tf2_ros.TransformListener(s.buf, s)
        s.br = tf2_ros.TransformBroadcaster(s)
        s.status = s.create_publisher(String, '~/status', 10)
        # The tag layout drawn in the ARENA frame, so RViz can show where each
        # tag is SUPPOSED to be. Compare against the tag_<id> frames that
        # apriltag_ros publishes from what the camera actually saw: if the
        # alignment is right the two coincide, and any gap between them IS the
        # localisation error, visible directly rather than inferred from logs.
        # TRANSIENT_LOCAL so a late-joining RViz still receives it.
        s.markers = s.create_publisher(
            MarkerArray, '~/tag_layout',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST))
        s.create_timer(2.0, s.publish_markers)

        if HAVE_APRILTAG_MSGS:
            qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=5)
            s.create_subscription(AprilTagDetectionArray,
                                  g('detections_topic').value, s.on_dets, qos)
        else:
            s.get_logger().error(
                'apriltag_msgs not found. Install with:\n'
                '  sudo apt install ros-jazzy-apriltag-ros ros-jazzy-apriltag-msgs')

        # Republish at a steady rate: a transform consumed by the mission and
        # by RViz should not blink out between detections.
        s.create_timer(0.05, s.publish)
        s.create_timer(2.0, s.report)
        s.get_logger().info(
            f'aligning {s.arena_frame} -> {s.world_frame} from {len(s.tags)} '
            f'tag(s), mode={s.mode}')

    # ------------------------------------------------------------ detections
    def on_dets(s, msg):
        for det in msg.detections:
            tid = int(getattr(det, 'id', -1))
            if tid not in s.tags:
                # A misread identifier gives a confident, completely wrong
                # answer, so anything not in the layout is dropped outright.
                s.n_rejected += 1
                s.reasons['unknown_id'] = s.reasons.get('unknown_id', 0) + 1
                continue
            if int(getattr(det, 'hamming', 0)) > s.max_hamming:
                s.n_rejected += 1
                s.reasons['hamming'] = s.reasons.get('hamming', 0) + 1
                continue
            if float(getattr(det, 'decision_margin', 1e9)) < s.min_margin:
                s.n_rejected += 1
                s.reasons['weak_margin'] = s.reasons.get('weak_margin', 0) + 1
                continue
            s.process_detection(tid, msg.header)

    def process_detection(s, tid, header):
        # NOT named `handle`: rclpy.Node exposes a `handle` property that its
        # own __init__ uses as a context manager, so defining a method with
        # that name makes Node construction fail with the memorable
        # "'method' object does not support the context manager protocol".
        # The detection message carries NO pose - only pixel corners and a
        # homography - so the camera -> tag transform must come from TF, which
        # apriltag_ros publishes for every tag it names. Reading it from the
        # tree also means the optical-frame convention is implemented once, by
        # the detector, instead of twice.
        tag_frame = f'{s.tag_prefix}{tid}'
        try:
            tf_bt = s.buf.lookup_transform(
                s.base_frame, tag_frame, rclpy.time.Time())
            tf_wb = s.buf.lookup_transform(
                s.world_frame, s.base_frame, rclpy.time.Time())
        except tf2_ros.TransformException as e:
            s.get_logger().debug(f'tag {tid}: {e}')
            s.n_rejected += 1
            s.reasons['no_tf'] = s.reasons.get('no_tf', 0) + 1
            return

        # ---- gate on measurement quality --------------------------------
        bx = tf_bt.transform.translation.x
        by = tf_bt.transform.translation.y
        rng = math.hypot(bx, by)
        if rng > s.max_range:
            s.n_rejected += 1
            s.reasons['too_far'] = s.reasons.get('too_far', 0) + 1
            return

        ax, ay, _az, ayaw = s.tags[tid]

        # ---- compose ------------------------------------------------------
        # TAG FRAME CONVENTION. apriltag_ros publishes the tag frame in the
        # OPTICAL convention: +Z out of the tag face toward the viewer, +X to
        # the right as printed, +Y down. This layout file instead defines each
        # tag's yaw as the direction its FACE NORMAL points, i.e. a frame whose
        # +X is the normal, +Y is left, +Z is up.
        #
        # Work it through for a tag on the east wall facing -x, viewed by a
        # camera looking +x with up +z (so the camera's right is -y):
        #     apriltag  X = right  = (0,-1,0)
        #     apriltag  Y = down   = (0, 0,-1)
        #     apriltag  Z = normal = (-1,0,0)
        #     ours      X = normal = (-1,0,0)   ->  equals apriltag Z
        #     ours      Y = left   = (0,-1,0)   ->  equals apriltag X
        # So the yaw read off the apriltag frame is the yaw of OUR +Y axis,
        # which sits 90 deg counter-clockwise of our +X. Hence the correction.
        #
        # Left uncorrected this produced a beautifully repeatable answer that
        # was wrong by almost exactly -90 deg (measured: -89.81 deg over 379
        # detections, +/-1 mm), which is the signature of a fixed frame
        # convention error rather than noise or calibration.
        TAG_FRAME_YAW_OFFSET = math.pi / 2.0
        T_base_tag = mat_from_xyzyaw(
            bx, by, yaw_of(tf_bt.transform.rotation) - TAG_FRAME_YAW_OFFSET)
        T_arena_tag = mat_from_xyzyaw(ax, ay, ayaw)
        T_world_base = mat_from_xyzyaw(tf_wb.transform.translation.x,
                                       tf_wb.transform.translation.y,
                                       yaw_of(tf_wb.transform.rotation))
        T_arena_base = T_arena_tag @ np.linalg.inv(T_base_tag)
        T_new = T_arena_base @ np.linalg.inv(T_world_base)

        # INCIDENCE, computed properly. The first version used
        # atan2(-by, -bx) on the tag's position in the base frame, which is the
        # tag's BEARING, not how obliquely it is being viewed - a meaningless
        # gate that rejected 770 perfectly good detections while letting
        # edge-on ones through. Incidence needs the tag's ORIENTATION, so take
        # it from the solved geometry: the rover's implied arena position
        # against the tag's known arena position and facing, both of which are
        # trustworthy inputs rather than noisy per-frame estimates.
        # A tag viewed well off its normal has poorly conditioned corner
        # geometry and its pose degrades quickly, which is worth rejecting.
        rx, ry, _ = xyzyaw_from_mat(T_arena_base)
        vx, vy = rx - ax, ry - ay
        vn = math.hypot(vx, vy)
        if vn > 1e-6:
            cos_inc = (vx * math.cos(ayaw) + vy * math.sin(ayaw)) / vn
            incidence = math.acos(max(-1.0, min(1.0, cos_inc)))
            if incidence > s.max_inc:
                s.n_rejected += 1
                s.reasons['oblique'] = s.reasons.get('oblique', 0) + 1
                return

        with s.lock:
            if s.frozen:
                return
            s.recent.add(tid)
            if s.T is None:
                s.T = T_new
                s.n_used += 1
                x, y, yaw = xyzyaw_from_mat(s.T)
                s.get_logger().info(
                    f'FIRST FIX from tag {tid} at {rng:.2f} m: '
                    f'{s.arena_frame} <- {s.world_frame} = '
                    f'({x:+.3f}, {y:+.3f}) m, {math.degrees(yaw):+.2f} deg')
                return

            ox, oy, oyaw = xyzyaw_from_mat(s.T)
            nx, ny, nyaw = xyzyaw_from_mat(T_new)
            jump = math.hypot(nx - ox, ny - oy)
            if jump > s.confirm_jump:
                # Require two consecutive detections to agree before accepting
                # a large correction; one bad fix should not move the world.
                if s.pending is not None and \
                        math.hypot(nx - s.pending[0], ny - s.pending[1]) < 0.10:
                    s.get_logger().warn(
                        f'accepting {jump:.2f} m correction from tag {tid} '
                        f'(confirmed by a second detection)')
                    s.pending = None
                else:
                    s.pending = (nx, ny, nyaw)
                    s.n_rejected += 1
                    return
            else:
                s.pending = None

            if s.mode == 'startup':
                a = 1.0 / (s.n_used + 1)        # running average while parked
            else:
                a = s.blend
            s.T = mat_from_xyzyaw(ox + a * (nx - ox),
                                  oy + a * (ny - oy),
                                  oyaw + a * wrap(nyaw - oyaw))
            s.n_used += 1

    # ------------------------------------------------------------- publishing
    def publish(s):
        with s.lock:
            if s.T is None or s.n_used < s.min_dets:
                return
            x, y, yaw = xyzyaw_from_mat(s.T)
        t = TransformStamped()
        t.header.stamp = s.get_clock().now().to_msg()
        t.header.frame_id = s.arena_frame
        t.child_frame_id = s.world_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        s.br.sendTransform(t)

    def publish_markers(s):
        ma = MarkerArray()
        now = s.get_clock().now().to_msg()
        for i, (tid, (ax, ay, az, ayaw)) in enumerate(sorted(s.tags.items())):
            # the plate itself
            m = Marker()
            m.header.frame_id = s.arena_frame
            m.header.stamp = now
            m.ns = 'tag_layout'
            m.id = tid
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = ax
            m.pose.position.y = ay
            m.pose.position.z = az
            m.pose.orientation.z = math.sin(ayaw / 2.0)
            m.pose.orientation.w = math.cos(ayaw / 2.0)
            m.scale.x = 0.02          # thin in the face-normal direction
            m.scale.y = 0.30
            m.scale.z = 0.30
            fresh = tid in s.recent
            m.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=0.9) if fresh else \
                ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.5)
            ma.markers.append(m)
            # an arrow along the face normal, so orientation is unambiguous
            a = Marker()
            a.header = m.header
            a.ns = 'tag_normal'
            a.id = tid
            a.type = Marker.ARROW
            a.action = Marker.ADD
            a.pose = m.pose
            a.scale.x = 0.45
            a.scale.y = 0.04
            a.scale.z = 0.04
            a.color = m.color
            ma.markers.append(a)
            # id label
            t = Marker()
            t.header = m.header
            t.ns = 'tag_id'
            t.id = tid
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = ax
            t.pose.position.y = ay
            t.pose.position.z = az + 0.28
            t.pose.orientation.w = 1.0
            t.scale.z = 0.16
            t.text = f'tag {tid}'
            t.color = ColorRGBA(r=1.0, g=1.0, b=0.3, a=1.0)
            ma.markers.append(t)
        s.markers.publish(ma)
        s.recent = set()

    def freeze(s):
        """Stop updating (design A). Call once the rover starts moving."""
        with s.lock:
            s.frozen = True

    def report(s):
        with s.lock:
            if s.T is None:
                why = ' '.join(f'{k}={v}' for k, v in sorted(s.reasons.items()))
                msg = (f'NO FIX yet: {s.n_rejected} detection(s) rejected'
                       + (f' [{why}]' if why else '')
                       + '. The rover cannot place itself in the arena frame.')
            else:
                x, y, yaw = xyzyaw_from_mat(s.T)
                why = ' '.join(f'{k}={v}' for k, v in sorted(s.reasons.items()))
                msg = (f'{s.arena_frame} <- {s.world_frame}: '
                       f'({x:+.3f}, {y:+.3f}) m, {math.degrees(yaw):+.2f} deg | '
                       f'used {s.n_used}, rejected {s.n_rejected}'
                       + (f' [{why}]' if why else ''))
        s.status.publish(String(data=msg))
        s.get_logger().info(msg, throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    n = AprilTagLocalizer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
