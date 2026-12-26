#!/usr/bin/env python3
"""Locate the four coloured cubes of ARCh Site Preparation Activity 4 - BY HAND.

Rule 11.7.2 puts four 100 mm cubes - red, green, blue and white - somewhere in
the outdoor arena. Rule 11.7.4 pays 5 points each for reporting a position
within 300 mm of truth and 2 points within 600 mm.

WHY MANUAL
----------
The previous version thresholded the ZED image for saturated colours and gated
blobs on shape, size and depth. On real footage that is a false-detection
machine: sunlight, white balance, painted zone markings and anything colourful
on the rover all look like cubes, and a wrong cube costs the points as surely
as a missed one. A human looking at the feed does not make that mistake. So
this node does no detection at all: the operator recognises a cube, clicks
it, reads the depth, and anchors it to the SLAM map under its colour.

HOW TO USE
----------
On the laptop open  http://<jetson-ip>:8082  (port: web_port).

  * Click anywhere on the live ZED image. The view freezes on that frame and
    shows the depth at the click and the point in the report frame. Click
    again on the frozen frame to re-aim; nothing is stored yet.
  * If it is a cube, press R / G / B / W (or the buttons) to anchor it. The
    point is moved half a cube further along the view ray, because what you
    clicked is the near face and the answer is the cube's centre.
  * Space (or "Live") goes back to the live view. Freeze first if the rover is
    moving, so the cube does not slide out from under the cursor.
  * Anchor each cube 2-3 times from different places: the estimate is the
    weighted mean (closer looks count more), and the spread shown next to it
    is a direct check of how well the looks agree. Undo removes the colour's
    last anchor, Clear all of them.

The anchors appear on /cube_detector/cubes (RViz, and Foxglove - the topic is
whitelisted in foxglove.launch.py) and are written to <output_dir>/cubes.csv
for map_report.py on every change. Every individual anchor is kept in
cube_anchors.csv in the same folder and reloaded if the node restarts.

HOW A CLICK BECOMES A COORDINATE
--------------------------------
  1. RGB and depth of the SAME capture are paired by exact stamp; a few recent
     pairs are kept (raw messages - nothing is decoded until someone asks).
  2. The page shows one of those frames by id, and the click comes back with
     that id. So the depth that is read is the depth of the image the operator
     actually looked at, not of whatever arrived since.
  3. Depth at the click: the ZED leaves holes on flat, textureless faces - a
     cube face is exactly that - so a small window around the pixel is read.
     With depth at the pixel itself, the window values within 3% of it are
     averaged (noise only). Without it, the 20th percentile of the window is
     taken: biased to the FOREGROUND, because the thing clicked stands in front
     of what is behind it.
  4. Back-projected through the camera intrinsics into the optical frame, and
     transformed to the report frame with TF AT THE IMAGE STAMP - while the
     rover turns, the latest TF puts the point metres from where the image saw
     it (measured on the old detector: 50-900 px of re-projection error).

The answer frame is free: rule 11.7.3 asks for coordinates relative to the
rover's starting area, which is what start_area (site_prep_mapping.launch.py,
start_pose:=) or odom (the rover's start pose) already is.

ON THE REAL ROVER
-----------------
  * The ZED publishes bgra8; decode() swaps channels by encoding.
  * zed2i_mapping.yaml sets depth_texture_conf 90, which drops depth on
    textureless patches. If clicks on cube faces keep saying "no depth", click
    an edge or corner of the cube, or raise it (100 keeps all depth).
"""
import csv
import io
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import tf2_ros
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

try:
    import cv2
except ImportError:                 # JPEG through Pillow instead
    cv2 = None
    from PIL import Image as PILImage

COLOURS = ('red', 'green', 'blue', 'white')
MARKER_RGB = {'red': (1.0, 0.1, 0.1), 'green': (0.1, 0.9, 0.2),
              'blue': (0.2, 0.3, 1.0), 'white': (1.0, 1.0, 1.0)}


def quat_to_matrix(t):
    """4x4 homogeneous matrix from a geometry_msgs TransformStamped."""
    q, p = t.transform.rotation, t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [p.x, p.y, p.z]
    return M


def decode_rgb(r):
    """Image message -> HxWx3 uint8, R G B order."""
    ch = r.step // r.width
    a = np.frombuffer(r.data, dtype=np.uint8).reshape(r.height, r.step)[:, :r.width * ch]
    a = a.reshape(r.height, r.width, ch)
    if r.encoding.startswith('bgr'):
        return a[:, :, 2::-1]       # bgra8 on the real ZED
    return a[:, :, :3]


def decode_depth(d):
    """Depth message -> HxW float32 metres, or None."""
    if d.encoding.startswith('32FC'):
        return np.frombuffer(d.data, dtype=np.float32).reshape(d.height, d.step // 4)[:, :d.width]
    if d.encoding == '16UC1':
        return np.frombuffer(d.data, dtype=np.uint16).reshape(
            d.height, d.step // 2)[:, :d.width].astype(np.float32) / 1000.0
    return None


def depth_at(depth, u, v, radius, lo, hi):
    """Depth in metres at pixel (u, v), or None - see step 3 of the docstring."""
    H, W = depth.shape
    win = depth[max(0, v - radius):min(H, v + radius + 1),
                max(0, u - radius):min(W, u + radius + 1)]
    win = win[np.isfinite(win) & (win > lo) & (win < hi)]
    if len(win) == 0:
        return None
    c = depth[v, u]
    if np.isfinite(c) and lo < c < hi:
        return float(win[np.abs(win - c) < 0.03 * c].mean())
    if len(win) < 3:
        return None
    return float(np.percentile(win, 20))


class CubeDetector(Node):

    def __init__(s):
        super().__init__('cube_detector')

        s.declare_parameter('image_topic', '/zed2i/zed_node/rgb/color/rect/image')
        s.declare_parameter('depth_topic', '/zed2i/zed_node/depth/depth_registered')
        s.declare_parameter('info_topic',
                            '/zed2i/zed_node/rgb/color/rect/camera_info')
        # odom, because rule 11.7.3 wants coordinates relative to the start
        # area and that is exactly where odom's origin is.
        s.declare_parameter('report_frame', 'odom')
        # The gz rgbd_camera stamps its images with the SENSOR frame (X
        # forward) while a real ZED stamps the OPTICAL frame (Z forward). The
        # depth image is a plain range image either way and back-projection
        # is done by hand, so the result is simply placed in the optical
        # frame - which exists in TF on both the simulated and the real rover.
        s.declare_parameter('camera_optical_frame',
                            'zed2i_left_camera_frame_optical')
        # BEST_EFFORT on the real rover: zed2i_*.yaml set
        # video.best_effort_qos, and a RELIABLE subscriber does not match a
        # best-effort publisher. The simulator's bridge publishes reliably;
        # set true there.
        s.declare_parameter('reliable_qos', False)
        # RGB and depth of one capture carry the same stamp; anything further
        # apart than this is two different viewpoints.
        s.declare_parameter('pair_tolerance', 0.005)
        # Frames offered to the page per second, and how many recent ones are
        # kept so a click can still find the frame it was made on.
        s.declare_parameter('max_rate_hz', 10.0)
        s.declare_parameter('keep_frames', 10)
        s.declare_parameter('web_port', 8082)
        # Width of the JPEG sent to the browser. Clicks are scaled back to the
        # full-resolution depth image, so this only costs Wi-Fi.
        s.declare_parameter('stream_width', 960)
        s.declare_parameter('jpeg_quality', 70)
        # Depth window half-size in full-resolution pixels (2 -> 5x5). A
        # 100 mm cube at 8 m is ~7 px wide, so keep it small.
        s.declare_parameter('probe_radius', 2)
        s.declare_parameter('min_range', 0.3)
        s.declare_parameter('max_range', 20.0)
        s.declare_parameter('cube_size', 0.10)
        # Anchor weight 1 / (sigma_pose^2 + (sigma_per_m * range)^2): closer
        # looks count more, but every look inherits the pose error of its
        # moment, so a near one cannot outvote all the others.
        s.declare_parameter('sigma_pose', 0.15)
        s.declare_parameter('sigma_per_m', 0.02)
        s.declare_parameter('ground_truth_file', '')
        # Mission run folder (site_prep_mapping.launch.py): cubes.csv is
        # rewritten there on every change, ready for the judges (rule 11.7.5).
        s.declare_parameter('output_dir', '')

        g = lambda k: s.get_parameter(k).value  # noqa: E731
        s.report_frame = g('report_frame')
        s.optical_frame = g('camera_optical_frame')
        s.pair_tol = float(g('pair_tolerance'))
        s.min_period = 1.0 / max(float(g('max_rate_hz')), 1e-3)
        s.stream_width = int(g('stream_width'))
        s.jpeg_quality = int(g('jpeg_quality'))
        s.radius = int(g('probe_radius'))
        s.rng_lo, s.rng_hi = float(g('min_range')), float(g('max_range'))
        s.cube_size = float(g('cube_size'))
        s.sigma0, s.sigma_k = float(g('sigma_pose')), float(g('sigma_per_m'))
        s.out_dir = os.path.expanduser(g('output_dir') or '')

        s.truth = {}
        gt = g('ground_truth_file')
        if gt and os.path.exists(gt):
            with open(gt) as f:
                s.truth = yaml.safe_load(f).get('cubes', {})
            s.get_logger().info(f'ground truth loaded for scoring: {list(s.truth)}')

        # Shared with the web server thread: everything below under s.lock.
        s.lock = threading.Lock()
        s.K = None                          # fx, fy, cx, cy
        s.rgb_q = deque(maxlen=4)
        s.depth_q = deque(maxlen=4)
        s.frames = deque(maxlen=int(g('keep_frames')))   # (id, rgb msg, depth msg)
        s.pinned = None                     # the frame the operator froze on
        s.next_id = 1
        s.last_stamp = -1.0
        s.jpeg_cache = (0, b'')
        s.probe = None                      # last click, waiting to be anchored
        s.anchors = {c: [] for c in COLOURS}
        s.load_anchors()

        s.buf = tf2_ros.Buffer()
        s.tl = tf2_ros.TransformListener(s.buf, s)

        rel = ReliabilityPolicy.RELIABLE if g('reliable_qos') \
            else ReliabilityPolicy.BEST_EFFORT
        qos = QoSProfile(reliability=rel, history=HistoryPolicy.KEEP_LAST, depth=2)
        s.create_subscription(CameraInfo, g('info_topic'), s.on_info, qos)
        s.create_subscription(Image, g('image_topic'), s.on_rgb, qos)
        s.create_subscription(Image, g('depth_topic'), s.on_depth, qos)

        s.markers = s.create_publisher(MarkerArray, '~/cubes', 1)
        s.status = s.create_publisher(String, '~/status', 10)
        s.dirty = True
        s.create_timer(0.5, s.tick)
        s.create_timer(10.0, s.report)

        port = int(g('web_port'))
        s.http = ThreadingHTTPServer(('0.0.0.0', port), make_handler(s))
        s.http.daemon_threads = True
        threading.Thread(target=s.http.serve_forever, daemon=True).start()
        s.get_logger().info(
            f'manual cube picker on http://<this-host>:{port} ; anchors reported in '
            f'"{s.report_frame}" (= the rover start area, per rule 11.7.3)')

    # -------------------------------------------------------------- inputs
    def on_info(s, m):
        if s.K is None:
            s.K = (m.k[0], m.k[4], m.k[2], m.k[5])
            s.get_logger().info('intrinsics: fx=%.1f fy=%.1f cx=%.1f cy=%.1f' % s.K)

    @staticmethod
    def _t(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_rgb(s, m):
        s.rgb_q.append(m)
        s.pair()

    def on_depth(s, m):
        s.depth_q.append(m)
        s.pair()

    def pair(s):
        """Keep the newest RGB/depth pair with matching stamps, at most max_rate_hz."""
        for r in reversed(s.rgb_q):
            tr = s._t(r)
            if tr <= s.last_stamp:
                return
            for d in s.depth_q:
                if abs(s._t(d) - tr) <= s.pair_tol:
                    if tr - s.last_stamp >= s.min_period:
                        with s.lock:
                            s.frames.append((s.next_id, r, d))
                            s.next_id += 1
                        s.last_stamp = tr
                    return

    def frame(s, fid):
        """(id, rgb, depth) for a frame id still held, else None. Caller holds lock."""
        if s.pinned and s.pinned[0] == fid:
            return s.pinned
        return next((f for f in s.frames if f[0] == fid), None)

    # ---------------------------------------------------- web: the operator
    def latest_jpeg(s, since):
        """(id, jpeg bytes) of the newest frame if newer than `since`, else None."""
        with s.lock:
            if not s.frames or s.frames[-1][0] <= since:
                return None
            fid, r, _ = s.frames[-1]
            if s.jpeg_cache[0] == fid:
                return s.jpeg_cache
        rgb = decode_rgb(r)
        h = int(round(r.height * s.stream_width / r.width))
        if cv2 is not None:
            img = cv2.resize(np.ascontiguousarray(rgb[:, :, ::-1]), (s.stream_width, h),
                             interpolation=cv2.INTER_AREA)
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, s.jpeg_quality])
            data = jpg.tobytes() if ok else b''
        else:
            b = io.BytesIO()
            PILImage.fromarray(np.ascontiguousarray(rgb)).resize((s.stream_width, h)).save(
                b, 'JPEG', quality=s.jpeg_quality)
            data = b.getvalue()
        with s.lock:
            s.jpeg_cache = (fid, data)
        return s.jpeg_cache

    def pin(s, fid):
        with s.lock:
            f = s.frame(fid)
            if f is None:
                return False
            s.pinned = f
            return True

    def do_probe(s, fid, fu, fv):
        """Click at (fu, fv), fractions of the image size, on frame `fid`."""
        with s.lock:
            f = s.frame(fid)
            if f is not None:
                s.pinned = f
        if f is None:
            return {'ok': False, 'msg': 'that frame is no longer held - click again'}
        if s.K is None:
            return {'ok': False, 'msg': 'no camera_info received yet'}
        _, r, d = f
        depth = decode_depth(d)
        if depth is None:
            return {'ok': False, 'msg': f'unhandled depth encoding {d.encoding}'}
        H, W = depth.shape
        u = min(W - 1, max(0, int(fu * W)))
        v = min(H - 1, max(0, int(fv * H)))
        z = depth_at(depth, u, v, s.radius, s.rng_lo, s.rng_hi)
        if z is None:
            return {'ok': False, 'u': u, 'v': v,
                    'msg': 'no depth here (textureless, too near or too far) - '
                           'click a cube edge, or get closer'}
        fx, fy, cx, cy = s.K
        P = np.array([(u - cx) * z / fx, (v - cy) * z / fy, z, 1.0])
        stamp = rclpy.time.Time.from_msg(r.header.stamp)
        try:
            T = quat_to_matrix(s.buf.lookup_transform(s.report_frame, s.optical_frame, stamp))
        except Exception as e:
            return {'ok': False, 'u': u, 'v': v, 'depth': z,
                    'msg': f'depth {z:.2f} m, but no camera pose at that instant yet '
                           f'({type(e).__name__}) - click again in a second'}
        xyz = (T @ P)[:3]
        cam = T[:3, 3]
        with s.lock:
            s.probe = dict(xyz=xyz, cam=cam, range=z, stamp=s._t(r))
        return {'ok': True, 'u': u, 'v': v, 'depth': z, 'frame': s.report_frame,
                'xyz': [round(float(c), 3) for c in xyz]}

    def anchor(s, colour):
        with s.lock:
            p = s.probe
            if colour not in COLOURS or p is None:
                return {'ok': False, 'msg': 'click a cube first'}
            # The clicked point is on the near face; the centre is half a
            # cube further along the horizontal view ray.
            xyz = p['xyz'].copy()
            ray = xyz[:2] - p['cam'][:2]
            n = np.linalg.norm(ray)
            if n > 1e-6:
                xyz[:2] += ray / n * 0.5 * s.cube_size
            s.anchors[colour].append(dict(xyz=xyz, range=p['range'], cam=p['cam'],
                                          stamp=p['stamp']))
            s.probe = None
            s.dirty = True
        s.get_logger().info(f'{colour} anchored at ({xyz[0]:+.3f}, {xyz[1]:+.3f}, '
                            f'{xyz[2]:+.3f}) from {p["range"]:.2f} m')
        return {'ok': True}

    def remove(s, colour, everything):
        with s.lock:
            if colour in COLOURS and s.anchors[colour]:
                if everything:
                    s.anchors[colour].clear()
                else:
                    s.anchors[colour].pop()
                s.dirty = True
        return {'ok': True}

    def estimate(s, colour):
        """(centre, n, closest range, spread) from the colour's anchors, or None."""
        a = s.anchors[colour]
        if not a:
            return None
        P = np.array([x['xyz'] for x in a])
        rng = np.array([x['range'] for x in a])
        w = 1.0 / (s.sigma0 ** 2 + (s.sigma_k * rng) ** 2)
        c = (P * w[:, None]).sum(0) / w.sum()
        spread = float(np.linalg.norm(P[:, :2] - c[:2], axis=1).max())
        return c, len(a), float(rng.min()), spread

    def state(s):
        with s.lock:
            out = {'frame': s.report_frame, 'cubes': {}}
            for c in COLOURS:
                e = s.estimate(c)
                if e:
                    out['cubes'][c] = {'xyz': [round(float(v), 3) for v in e[0]], 'n': e[1],
                                       'closest': round(e[2], 2), 'spread': round(e[3], 3)}
            return out

    # ------------------------------------------------------------- outputs
    def tick(s):
        with s.lock:
            dirty, s.dirty = s.dirty, False
        if dirty:
            s.save_anchors()
            s.write_csv()
        s.publish_markers()

    def publish_markers(s):
        ma = MarkerArray()
        m = Marker()
        m.action = Marker.DELETEALL         # undo / clear must remove markers too
        ma.markers.append(m)
        now = s.get_clock().now().to_msg()
        with s.lock:
            for i, c in enumerate(COLOURS):
                e = s.estimate(c)
                if e is None:
                    continue
                col = MARKER_RGB[c]
                m = Marker()
                m.header.frame_id = s.report_frame
                m.header.stamp = now
                m.ns, m.id, m.type, m.action = 'cube_estimate', i, Marker.CUBE, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, e[0])
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = s.cube_size
                m.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.95)
                ma.markers.append(m)

                t = Marker()
                t.header = m.header
                t.ns, t.id, t.type, t.action = 'cube_label', i, Marker.TEXT_VIEW_FACING, Marker.ADD
                t.pose.position.x, t.pose.position.y = float(e[0][0]), float(e[0][1])
                t.pose.position.z = float(e[0][2]) + 0.25
                t.pose.orientation.w = 1.0
                t.scale.z = 0.18
                t.text = f'{c} x{e[1]} ±{e[3]:.2f}m'
                t.color = ColorRGBA(r=1.0, g=1.0, b=0.3, a=1.0)
                ma.markers.append(t)

                # Every individual anchor, so disagreeing looks are visible.
                k = Marker()
                k.header = m.header
                k.ns, k.id, k.type, k.action = 'cube_anchors', i, Marker.SPHERE_LIST, Marker.ADD
                k.pose.orientation.w = 1.0
                k.scale.x = k.scale.y = k.scale.z = 0.04
                k.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.6)
                for a in s.anchors[c]:
                    pt = type(m.pose.position)()
                    pt.x, pt.y, pt.z = map(float, a['xyz'])
                    k.points.append(pt)
                ma.markers.append(k)
        s.markers.publish(ma)

    def report(s):
        lines, pts = [], 0
        with s.lock:
            ests = {c: s.estimate(c) for c in COLOURS}
        for c in COLOURS:
            e = ests[c]
            if e is None:
                lines.append(f'  {c:6s} not anchored')
                continue
            p, n, closest, spread = e
            line = (f'  {c:6s} ({p[0]:+7.3f}, {p[1]:+7.3f}, {p[2]:+6.3f})  '
                    f'anchors={n} closest={closest:5.2f} m spread={spread:.2f} m')
            if c in s.truth:
                t = s.truth[c]
                err = math.hypot(p[0] - t['x'], p[1] - t['y'])
                got = 5 if err <= 0.300 else (2 if err <= 0.600 else 0)
                pts += got
                line += f'  err={err:.3f} m -> {got} pts'
            lines.append(line)
        msg = 'cube anchors in "%s" (rover start frame):\n%s' % (s.report_frame, '\n'.join(lines))
        if s.truth:
            msg += f'\n  ACTIVITY 4 CUBE SCORE: {pts} / 20'
        s.get_logger().info(msg)
        s.status.publish(String(data=msg))

    def write_csv(s):
        """cubes.csv, in the columns map_report.py and map_render.py read."""
        if not s.out_dir:
            return
        rows = ['colour,x_m,y_m,z_m,sightings,closest_range_m,rival_clusters,frame,viewpoints']
        with s.lock:
            for c in COLOURS:
                e = s.estimate(c)
                if e is None:
                    rows.append(f'{c},,,,0,,,{s.report_frame},0')
                    continue
                p, n, closest, _ = e
                rows.append(f'{c},{p[0]:.3f},{p[1]:.3f},{p[2]:.3f},{n},{closest:.2f},0,'
                            f'{s.report_frame},{n}')
        s._write('cubes.csv', '\n'.join(rows) + '\n')

    def save_anchors(s):
        if not s.out_dir:
            return
        rows = ['colour,x_m,y_m,z_m,range_m,cam_x,cam_y,stamp,frame']
        with s.lock:
            for c in COLOURS:
                for a in s.anchors[c]:
                    x, cam = a['xyz'], a['cam']
                    rows.append(f'{c},{x[0]:.3f},{x[1]:.3f},{x[2]:.3f},{a["range"]:.3f},'
                                f'{cam[0]:.3f},{cam[1]:.3f},{a["stamp"]:.3f},{s.report_frame}')
        s._write('cube_anchors.csv', '\n'.join(rows) + '\n')

    def load_anchors(s):
        """Anchors of this run made before a node restart."""
        path = os.path.join(s.out_dir, 'cube_anchors.csv') if s.out_dir else ''
        if not path or not os.path.exists(path):
            return
        with open(path) as f:
            for row in csv.DictReader(f):
                if row['colour'] in COLOURS and row.get('frame') == s.report_frame:
                    s.anchors[row['colour']].append(dict(
                        xyz=np.array([float(row[k]) for k in ('x_m', 'y_m', 'z_m')]),
                        range=float(row['range_m']), stamp=float(row['stamp']),
                        cam=np.array([float(row['cam_x']), float(row['cam_y']), 0.0])))
        n = sum(len(v) for v in s.anchors.values())
        s.get_logger().info(f'reloaded {n} cube anchor(s) from {path}')

    def _write(s, name, text):
        try:
            os.makedirs(s.out_dir, exist_ok=True)
            path = os.path.join(s.out_dir, name)
            with open(path + '.tmp', 'w') as f:
                f.write(text)
            os.replace(path + '.tmp', path)
        except OSError as e:
            s.get_logger().warn(f'{name} not written: {e}', throttle_duration_sec=30.0)


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body=b'', ctype='application/json', headers=()):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in headers:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj):
            self._send(200, json.dumps(obj).encode())

        def do_GET(self):
            path, _, query = self.path.partition('?')
            if path == '/':
                self._send(200, PAGE.encode(), 'text/html; charset=utf-8')
            elif path == '/frame.jpg':
                since = int(dict(kv.split('=', 1) for kv in query.split('&') if '=' in kv)
                            .get('since', 0))
                f = node.latest_jpeg(since)
                if f is None:
                    self._send(204)
                else:
                    self._send(200, f[1], 'image/jpeg', [('X-Frame-Id', str(f[0]))])
            elif path == '/state':
                self._json(node.state())
            else:
                self._send(404)

        def do_POST(self):
            try:
                n = int(self.headers.get('Content-Length', 0))
                q = json.loads(self.rfile.read(n) or b'{}')
                if self.path == '/probe':
                    self._json(node.do_probe(int(q['frame']), float(q['u']), float(q['v'])))
                elif self.path == '/pin':
                    self._json({'ok': node.pin(int(q['frame']))})
                elif self.path == '/anchor':
                    self._json(node.anchor(q.get('colour')))
                elif self.path in ('/undo', '/clear'):
                    self._json(node.remove(q.get('colour'), self.path == '/clear'))
                else:
                    self._send(404)
            except Exception as e:
                self._json({'ok': False, 'msg': f'{type(e).__name__}: {e}'})
    return Handler


PAGE = r'''<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Cube picker</title>
<style>
 body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
 #wrap{display:flex;flex-wrap:wrap;gap:12px;padding:12px}
 #view{position:relative;flex:1 1 640px;max-width:1280px;line-height:0}
 #img{width:100%;cursor:crosshair;background:#000;min-height:200px}
 #mark{position:absolute;width:24px;height:24px;margin:-12px 0 0 -12px;border:2px solid #ff0;
       border-radius:50%;pointer-events:none;display:none;box-shadow:0 0 0 1px #000}
 #mode{position:absolute;left:8px;top:8px;line-height:1.4;padding:2px 8px;border-radius:4px;
       background:#0a0c;font-weight:600}
 #mode.frozen{background:#c60c}
 #side{flex:0 1 340px}
 #readout{background:#222;border-radius:6px;padding:10px;min-height:48px;margin-bottom:10px;
          font:13px ui-monospace,monospace;white-space:pre-wrap}
 button{font:inherit;padding:8px 10px;margin:2px;border:0;border-radius:5px;cursor:pointer;
        background:#333;color:#eee}
 .c-red{background:#b22}.c-green{background:#282}.c-blue{background:#24b}
 .c-white{background:#ddd;color:#111}
 table{width:100%;border-collapse:collapse;margin-top:10px;font:13px ui-monospace,monospace}
 td{padding:4px;border-top:1px solid #333}
 .small{padding:3px 6px;font-size:12px}
 .help{color:#888;font-size:12px;margin-top:10px;line-height:1.5}
</style></head><body>
<div id="wrap">
 <div id="view"><img id="img" alt="waiting for the ZED..."><div id="mark"></div>
  <div id="mode">LIVE</div></div>
 <div id="side">
  <div id="readout">Click a point on the image.</div>
  <div><button id="live">Freeze (space)</button></div>
  <div>Anchor the clicked point as:<br>
   <button class="c-red" data-c="red">Red (R)</button>
   <button class="c-green" data-c="green">Green (G)</button>
   <button class="c-blue" data-c="blue">Blue (B)</button>
   <button class="c-white" data-c="white">White (W)</button></div>
  <table id="tab"></table>
  <div class="help">Click = freeze that frame and read its depth. Re-click to re-aim.
   R/G/B/W anchors it (moved half a cube back to the cube centre). Anchor each cube
   2-3 times from different spots; "spread" is how far the looks disagree.
   U = undo the last anchor of the colour pressed next.</div>
 </div>
</div>
<script>
const img=document.getElementById('img'),mark=document.getElementById('mark'),
 mode=document.getElementById('mode'),out=document.getElementById('readout'),
 liveBtn=document.getElementById('live');
let shown=0,frozen=false,url=null,undoNext=false;
const post=(p,b)=>fetch(p,{method:'POST',body:JSON.stringify(b)}).then(r=>r.json());
function setFrozen(f){frozen=f;mode.textContent=f?'FROZEN frame '+shown:'LIVE';
 mode.className=f?'frozen':'';liveBtn.textContent=f?'Live (space)':'Freeze (space)';
 if(!f)mark.style.display='none';}
async function poll(){
 while(true){
  if(!frozen){try{const r=await fetch('/frame.jpg?since='+shown);
   if(r.status==200){const id=+r.headers.get('X-Frame-Id'),b=await r.blob();
    if(!frozen){if(url)URL.revokeObjectURL(url);url=URL.createObjectURL(b);img.src=url;shown=id;}
    continue;}}catch(e){}}
  await new Promise(r=>setTimeout(r,frozen?300:80));}}
img.addEventListener('click',async e=>{
 if(!shown)return;const b=img.getBoundingClientRect();
 const u=(e.clientX-b.left)/b.width,v=(e.clientY-b.top)/b.height;
 setFrozen(true);mark.style.left=(u*100)+'%';mark.style.top=(v*100)+'%';mark.style.display='block';
 out.textContent='reading depth...';
 const r=await post('/probe',{frame:shown,u,v});
 if(r.ok)out.textContent=`pixel (${r.u}, ${r.v})\ndepth  ${r.depth.toFixed(2)} m\n${r.frame}  x ${r.xyz[0].toFixed(2)}  y ${r.xyz[1].toFixed(2)}  z ${r.xyz[2].toFixed(2)}\n\nR / G / B / W to anchor`;
 else out.textContent=r.msg;});
liveBtn.onclick=toggle;
async function toggle(){if(frozen){setFrozen(false);}else if(shown){await post('/pin',{frame:shown});setFrozen(true);}}
async function act(c){
 if(undoNext){undoNext=false;await post('/undo',{colour:c});}
 else{const r=await post('/anchor',{colour:c});out.textContent=r.ok?c+' anchored.':r.msg;}
 refresh();}
document.querySelectorAll('[data-c]').forEach(b=>b.onclick=()=>act(b.dataset.c));
document.addEventListener('keydown',e=>{
 const k={r:'red',g:'green',b:'blue',w:'white'}[e.key.toLowerCase()];
 if(k){act(k);}else if(e.key==' '){e.preventDefault();toggle();}
 else if(e.key.toLowerCase()=='u'){undoNext=true;out.textContent='undo: press R/G/B/W';}});
async function refresh(){
 const s=await fetch('/state').then(r=>r.json()),t=document.getElementById('tab');
 t.innerHTML='<tr><td>cube</td><td>x</td><td>y</td><td>n</td><td>spread</td><td></td></tr>';
 for(const c of ['red','green','blue','white']){const d=s.cubes[c],tr=document.createElement('tr');
  tr.innerHTML=d?`<td>${c}</td><td>${d.xyz[0].toFixed(2)}</td><td>${d.xyz[1].toFixed(2)}</td><td>${d.n}</td><td>${d.spread.toFixed(2)}</td>`
   :`<td>${c}</td><td colspan=4 style="color:#777">not anchored</td>`;
  const td=document.createElement('td');
  if(d){for(const [lbl,p] of [['undo','/undo'],['clear','/clear']]){const b=document.createElement('button');
   b.className='small';b.textContent=lbl;
   b.onclick=async()=>{if(p=='/clear'&&!confirm('Remove all '+c+' anchors?'))return;await post(p,{colour:c});refresh();};
   td.appendChild(b);}}
  tr.appendChild(td);t.appendChild(tr);}}
poll();refresh();setInterval(refresh,3000);
</script></body></html>'''


def main(args=None):
    rclpy.init(args=args)
    n = CubeDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.http.shutdown()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
