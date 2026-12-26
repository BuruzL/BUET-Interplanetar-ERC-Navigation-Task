#!/usr/bin/env python3
"""Dense, coloured 3-D map of the site: every lidar point, on the loop-closed path.

    /cloud_registered_body   FAST-LIO's FULL deskewed scan (base_footprint frame)
  + TF odom -> base_footprint at the scan stamp (FAST-LIO)
  + ZED 2i: rgb image (colours the lidar points) and depth (adds dense points
    near the rover, where stereo is accurate)
  + /aft_pgo_path            SC-PGO's loop-closed keyframe poses (map frame)
  -> <run_dir>/dense_map.pcd  (x y z rgb, 2.5 cm voxels, frame start_area)
     <run_dir>/dense_map.json (what went in: points, voxel, loop-closure corrections)
     /dense_map               (10 cm preview for RViz, odom frame)

Why not the maps the stack already has: FAST-LIO's /cloud_registered is its
15 cm-downsampled scan, and SC-PGO's /aft_pgo_map uses one scan every 2 m,
every second one of those, on a 40 cm grid - right for display, ~150 pts/m².

How it stays accurate when SC-PGO corrects drift: scans are kept in SUBMAPS,
each in the rover frame of its first scan (a submap spans <= 1 m of travel,
so FAST-LIO is locally exact inside it). When saving, every submap is placed
with its own correction  C = T_map<-odom  taken from the SC-PGO keyframe
nearest in time, i.e. a loop closure moves the old parts of the map, not
just the rover. Without loop closure C is the identity.
"""
import json
import math
import os
import time

import numpy as np
import rclpy
import tf2_ros
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_to_T(tr):
    t, q = tr.transform.translation, tr.transform.rotation
    T = np.eye(4)
    T[:3, :3] = quat_to_R(q.x, q.y, q.z, q.w)
    T[:3, 3] = (t.x, t.y, t.z)
    return T


def pose_to_T(p):
    T = np.eye(4)
    T[:3, :3] = quat_to_R(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
    T[:3, 3] = (p.position.x, p.position.y, p.position.z)
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def voxel_reduce(xyz, rgb, n_col, n, voxel):
    """Merge points sharing a voxel: mean position, mean colour over the
    points that HAD a colour (n_col), total count n."""
    k = np.floor(xyz / voxel).astype(np.int64)
    keys = (k[:, 0] + 1_000_000) * 4_000_000_000_000 + (k[:, 1] + 1_000_000) * 2_000_000 + (k[:, 2] + 1_000_000)
    uk, inv_idx = np.unique(keys, return_inverse=True)
    m = len(uk)
    cnt = np.bincount(inv_idx, weights=n, minlength=m)
    out_xyz = np.stack([np.bincount(inv_idx, weights=xyz[:, i] * n, minlength=m) for i in range(3)], 1)
    out_xyz /= cnt[:, None]
    ncol = np.bincount(inv_idx, weights=n_col, minlength=m)
    out_rgb = np.stack([np.bincount(inv_idx, weights=rgb[:, i] * n_col, minlength=m) for i in range(3)], 1)
    out_rgb /= np.maximum(ncol, 1e-9)[:, None]
    return out_xyz, out_rgb, ncol, cnt


def propagate_colour(xyz, rgb, has, radii=(0.10, 0.25)):
    """Give camera-less points the mean colour of the coloured points around them.

    The camera sees a cone ahead of the rover; the lidar sees all round, so a third
    to a half of the points are never in an image. Ground does not change colour
    within a few cm, so each uncoloured point takes the mean colour of the coloured
    points in its 10 cm cell, else in its 25 cm cell. Returns the filled mask."""
    filled = np.zeros(len(xyz), bool)
    todo = ~has
    for r in radii:
        if not todo.any() or not has.any():
            break
        def key(p):
            k = np.floor(p / r).astype(np.int64) + 1_000_000
            return (k[:, 0] * 2_000_000 + k[:, 1]) * 2_000_000 + k[:, 2]
        kc = key(xyz[has])
        uk, inv_idx = np.unique(kc, return_inverse=True)
        cnt = np.bincount(inv_idx, minlength=len(uk))
        mean = np.stack([np.bincount(inv_idx, rgb[has][:, i], len(uk)) for i in range(3)], 1) / cnt[:, None]
        q = np.nonzero(todo)[0]
        kq = key(xyz[q])
        pos = np.clip(np.searchsorted(uk, kq), 0, len(uk) - 1)
        hit = uk[pos] == kq
        rgb[q[hit]] = mean[pos[hit]]
        filled[q[hit]] = True
        todo[q[hit]] = False
    return filled


class Submap:
    """Points in the base frame of the submap's first scan (the anchor)."""

    def __init__(self, T_odom_anchor, stamp):
        self.T = T_odom_anchor
        self.T_inv = inv(T_odom_anchor)
        self.t0 = self.t1 = stamp
        self.parts = []        # [(xyz, rgb, n_col, n)] waiting for a reduce
        self.raw = 0
        self.xyz = np.zeros((0, 3))
        self.rgb = np.zeros((0, 3))
        self.ncol = np.zeros(0)
        self.n = np.zeros(0)
        self.cam = 0

    def add(self, xyz_odom, rgb, col_w, stamp):
        xyz = xyz_odom @ self.T_inv[:3, :3].T + self.T_inv[:3, 3]
        self.parts.append((xyz, rgb, col_w.astype(float), np.ones(len(xyz))))
        self.raw += len(xyz)
        self.t1 = max(self.t1, stamp)

    def reduce(self, voxel):
        if not self.parts:
            return
        xyz = np.concatenate([self.xyz] + [p[0] for p in self.parts])
        rgb = np.concatenate([self.rgb] + [p[1] for p in self.parts])
        ncol = np.concatenate([self.ncol] + [p[2] for p in self.parts])
        n = np.concatenate([self.n] + [p[3] for p in self.parts])
        self.parts = []
        self.xyz, self.rgb, self.ncol, self.n = voxel_reduce(xyz, rgb, ncol, n, voxel)


class DenseMap(Node):
    def __init__(self):
        super().__init__('dense_map')
        p = self.declare_parameter
        self.voxel = float(p('voxel', 0.025).value)
        self.odom_frame = p('odom_frame', 'odom').value
        self.min_range = float(p('min_range', 0.6).value)
        self.max_range = float(p('max_range', 20.0).value)       # lidar points kept [m]
        self.submap_m = float(p('submap_m', 1.0).value)
        self.submap_deg = float(p('submap_deg', 20.0).value)
        self.submap_s = float(p('submap_s', 10.0).value)
        # camera: colour for lidar points up to colour_range, depth points up to depth_range
        self.colour_range = float(p('colour_range', 12.0).value)
        self.depth_range = float(p('depth_range', 3.5).value)
        self.depth_min = float(p('depth_min', 0.5).value)
        self.depth_stride = int(p('depth_stride', 2).value)
        self.depth_hz = float(p('depth_hz', 2.0).value)
        self.max_dt = float(p('max_dt', 0.3).value)
        self.zbuf_px = int(p('zbuf_px', 4).value)
        self.run_dir = os.path.expanduser(p('run_dir', '').value)
        self.autosave_s = float(p('autosave_s', 120.0).value)
        # start_area <- map: the rover's start pose in the briefing's start-area frame
        sx, sy, syaw = [float(v) for v in p('start_pose', [0.0, 0.0, 0.0]).value]
        self.T_area_map = np.eye(4)
        c, s = math.cos(math.radians(syaw)), math.sin(math.radians(syaw))
        self.T_area_map[:2, :2] = [[c, -s], [s, c]]
        self.T_area_map[:2, 3] = (sx, sy)

        self.tf = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.K = None
        self.last_depth = 0.0
        self.submaps = []
        self.cur = None
        self.odom_hist = {}          # FAST-LIO /Odometry: stamp(ms) -> T_odom_base, for the corrections
        self.kf = []                 # SC-PGO keyframes: (stamp, T_map_base)
        self.scans = self.coloured_scans = self.depth_frames = 0
        self.preview = np.zeros((0, 3))
        self.preview_rgb = np.zeros((0, 3))

        # Camera QoS must match the publisher: the real ZED wrapper publishes best effort; the
        # Gazebo bridge publishes RELIABLE, and a best-effort subscriber loses every 2.7 MB frame.
        cam_qos = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE if p('reliable_qos', False).value
                             else ReliabilityPolicy.BEST_EFFORT)
        self.optical = p('camera_optical_frame', 'zed2i_left_camera_frame_optical').value
        self.imgs = []               # last few (stamp, image): pair each scan / depth with the nearest
        self.create_subscription(CameraInfo, p('info_topic', '/zed2i/zed_node/rgb/color/rect/camera_info').value,
                                 self.on_info, cam_qos)
        self.create_subscription(Image, p('image_topic', '/zed2i/zed_node/rgb/color/rect/image').value,
                                 self.on_image, cam_qos)
        self.create_subscription(Image, p('depth_topic', '/zed2i/zed_node/depth/depth_registered').value,
                                 self.on_depth, cam_qos)
        self.create_subscription(Odometry, p('odom_topic', '/Odometry').value, self.on_odom, 50)
        self.create_subscription(PointCloud2, p('cloud_topic', '/cloud_registered_body').value,
                                 self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Path, p('pgo_path_topic', '/aft_pgo_path').value, self.on_path, 2)
        self.pub = self.create_publisher(PointCloud2, '/dense_map', 1)
        self.create_timer(10.0, self.publish_preview)
        self.last_save = time.time()
        self.get_logger().info(
            f'dense map: full FAST-LIO scans, {self.voxel * 100:.1f} cm voxels, ZED colour <= '
            f'{self.colour_range:.0f} m, ZED depth points <= {self.depth_range:.1f} m'
            + (f' -> {self.run_dir}/dense_map.pcd' if self.run_dir else ''))

    # ---------------- inputs ----------------
    def on_info(self, m):
        self.K = np.array(m.k, dtype=float).reshape(3, 3)

    def on_image(self, m):
        ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(m.encoding)
        if ch is None:
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
        a = a.reshape(m.height, m.width, ch)[:, :, :3]
        if m.encoding.startswith('bgr'):
            a = a[:, :, ::-1]
        self.imgs = (self.imgs + [(Time.from_msg(m.header.stamp).nanoseconds * 1e-9,
                                   np.ascontiguousarray(a))])[-4:]

    def image_near(self, stamp):
        if not self.imgs:
            return None
        best = min(self.imgs, key=lambda im: abs(im[0] - stamp))
        return best if abs(best[0] - stamp) <= self.max_dt else None

    def on_odom(self, m):
        self.odom_hist[round(Time.from_msg(m.header.stamp).nanoseconds * 1e-6)] = pose_to_T(m.pose.pose)

    def on_path(self, m):
        self.kf = [(Time.from_msg(ps.header.stamp).nanoseconds * 1e-9, pose_to_T(ps.pose))
                   for ps in m.poses]

    def lookup(self, target, source, stamp):
        try:
            return tf_to_T(self.tf.lookup_transform(target, source, Time(seconds=stamp),
                                                    timeout=Duration(seconds=0.05)))
        except tf2_ros.TransformException:
            return None

    def on_cloud(self, m):
        stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        T = self.lookup(self.odom_frame, m.header.frame_id, stamp)
        if T is None:
            return
        pts = pc2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float64)
        r = np.linalg.norm(pts, axis=1)
        pts = pts[(r > self.min_range) & (r < self.max_range)]
        if len(pts) == 0:
            return
        self.scans += 1
        xyz = pts @ T[:3, :3].T + T[:3, 3]
        rgb, has = self.colour(xyz, stamp)
        self.submap_for(T, stamp).add(xyz, rgb, has, stamp)
        if self.run_dir and time.time() - self.last_save > self.autosave_s:
            self.save('autosave')

    def colour(self, xyz_odom, stamp):
        """Colour of each point from the latest image, z-buffered, with a WEIGHT.

        A voxel is seen in many frames; its colour is the weighted mean, and a
        view counts more when it is close (more pixels per voxel, less depth
        error in the projection) and near the image centre (no vignetting,
        least lens residual):  w = 1/(1 + (z/3 m)^2) * (1 - 0.5 r_img^2).
        Far, grazing, edge-of-image views still fill holes but do not wash
        out a sharp close-up colour."""
        rgb = np.zeros((len(xyz_odom), 3))
        has = np.zeros(len(xyz_odom))
        im = self.image_near(stamp)
        if self.K is None or im is None:
            return rgb, has
        t_img, img = im
        T = self.lookup(self.optical, self.odom_frame, t_img)
        if T is None:
            return rgb, has
        c = xyz_odom @ T[:3, :3].T + T[:3, 3]
        ok = (c[:, 2] > 0.3) & (c[:, 2] < self.colour_range)
        idx = np.nonzero(ok)[0]
        c = c[ok]
        h, w = img.shape[:2]
        u = self.K[0, 0] * c[:, 0] / c[:, 2] + self.K[0, 2]
        v = self.K[1, 1] * c[:, 1] / c[:, 2] + self.K[1, 2]
        ok = (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
        idx, u, v, z = idx[ok], u[ok].astype(int), v[ok].astype(int), c[ok, 2]
        if len(idx) == 0:
            return rgb, has
        cell = (v // self.zbuf_px) * (w // self.zbuf_px + 1) + (u // self.zbuf_px)
        nearest = np.full(cell.max() + 1, np.inf)
        np.minimum.at(nearest, cell, z)
        vis = z <= nearest[cell] + 0.3
        rgb[idx[vis]] = img[v[vis], u[vis]]
        ru = (u[vis] - w / 2) / (w / 2)
        rv = (v[vis] - h / 2) / (h / 2)
        has[idx[vis]] = (1.0 / (1.0 + (z[vis] / 3.0) ** 2)) * (1.0 - 0.5 * np.clip(ru * ru + rv * rv, 0, 1))
        self.coloured_scans += 1
        return rgb, has

    def on_depth(self, m):
        stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        if stamp - self.last_depth < 1.0 / max(self.depth_hz, 1e-3) or self.K is None \
                or self.cur is None:
            return
        im = self.image_near(stamp)
        if im is None or im[1].shape[0] != m.height or im[1].shape[1] != m.width:
            return
        img = im[1]
        if m.encoding == '32FC1':
            d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        elif m.encoding == '16UC1':
            d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width] * 1e-3
        else:
            return
        T = self.lookup(self.odom_frame, self.optical, stamp)
        if T is None:
            return
        self.last_depth = stamp
        s = self.depth_stride
        d = d[::s, ::s].astype(np.float64)
        vv, uu = np.mgrid[0:m.height:s, 0:m.width:s]
        ok = np.isfinite(d) & (d > self.depth_min) & (d < self.depth_range)
        z, u, v = d[ok], uu[ok], vv[ok]
        if len(z) == 0:
            return
        c = np.stack([(u - self.K[0, 2]) * z / self.K[0, 0], (v - self.K[1, 2]) * z / self.K[1, 1], z], 1)
        xyz = c @ T[:3, :3].T + T[:3, 3]
        # depth points: their own pixel's colour, full weight (they are close by construction)
        self.cur.add(xyz, img[v, u].astype(float), np.ones(len(z)), stamp)
        self.cur.cam += len(z)
        self.depth_frames += 1

    # ---------------- submaps ----------------
    def submap_for(self, T, stamp):
        cur = self.cur
        if cur is not None:
            d = np.linalg.norm(T[:3, 3] - cur.T[:3, 3])
            dyaw = math.degrees(abs(math.atan2(*(cur.T_inv[:3, :3] @ T[:3, :3])[[1, 0], 0])))
            if d < self.submap_m and dyaw < self.submap_deg and stamp - cur.t0 < self.submap_s:
                if cur.raw > 400_000:              # keep the raw buffer small while standing
                    cur.reduce(self.voxel)
                    cur.raw = len(cur.xyz)
                return cur
            self.close(cur)
        self.cur = Submap(T, stamp)
        return self.cur

    def close(self, sm):
        sm.reduce(self.voxel)
        if len(sm.xyz) == 0:
            return
        self.submaps.append(sm)
        # 10 cm coloured preview in odom (newest colour wins)
        pv = sm.xyz @ sm.T[:3, :3].T + sm.T[:3, 3]
        col = np.where(sm.ncol[:, None] > 0, sm.rgb, 150.0)
        xyz = np.concatenate([pv, self.preview])
        rgb = np.concatenate([col, self.preview_rgb])
        k = np.unique(np.floor(xyz / 0.10).astype(np.int64), axis=0, return_index=True)[1]
        self.preview, self.preview_rgb = xyz[k], rgb[k]

    def correction(self, stamp):
        """T_map<-odom at a time, from the SC-PGO keyframe nearest in time.

        A keyframe's stamp IS the /Odometry stamp SC-PGO took it from, so the pair
        (corrected pose, raw pose) is matched exactly - a pose even 0.1 s off would
        turn the rover's motion in that time into a fake correction."""
        valid = [(t, T) for t, T in self.kf if round(t * 1e3) in self.odom_hist]
        if not valid:
            return np.eye(4), 0.0
        t_kf, T_map_base = min(valid, key=lambda k: abs(k[0] - stamp))
        C = T_map_base @ inv(self.odom_hist[round(t_kf * 1e3)])
        return C, float(np.linalg.norm(C[:3, 3]))

    # ---------------- outputs ----------------
    def publish_preview(self):
        if len(self.preview) == 0:
            if self.scans == 0:
                self.get_logger().info('waiting for /cloud_registered_body + TF', throttle_duration_sec=30.0)
            return
        c = np.clip(self.preview_rgb, 0, 255).astype(np.uint32)
        data = np.zeros(len(self.preview), dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4'), ('rgb', 'u4')])
        data['x'], data['y'], data['z'] = self.preview.T
        data['rgb'] = (c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]
        msg = PointCloud2()
        msg.header.frame_id = self.odom_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height, msg.width = 1, len(data)
        msg.fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
                      for n, o in (('x', 0), ('y', 4), ('z', 8))]
        msg.fields.append(PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1))
        msg.is_bigendian, msg.point_step = False, 16
        msg.row_step, msg.is_dense = 16 * len(data), True
        msg.data = data.tobytes()
        self.pub.publish(msg)

    def save(self, why):
        self.last_save = time.time()
        if not self.run_dir:
            return
        subs = list(self.submaps)
        if self.cur is not None:
            self.cur.reduce(self.voxel)
            subs.append(self.cur)
        subs = [s for s in subs if len(s.xyz)]
        if not subs:
            self.get_logger().warn(f'{why}: no dense map yet - nothing saved')
            return
        t0 = time.time()
        corr = []
        acc = None
        chunk = []
        for i, sm in enumerate(subs):
            C, mag = self.correction(0.5 * (sm.t0 + sm.t1))
            corr.append(mag)
            T = self.T_area_map @ C @ sm.T
            chunk.append((sm.xyz @ T[:3, :3].T + T[:3, 3], sm.rgb, sm.ncol, sm.n))
            if sum(len(c[0]) for c in chunk) > 3_000_000 or i == len(subs) - 1:
                parts = chunk + ([acc] if acc is not None else [])
                acc = voxel_reduce(*[np.concatenate([p[k] for p in parts]) for k in range(4)], self.voxel)
                chunk = []
        xyz, rgb, ncol, n = acc
        seen = ncol > 0.0
        filled = propagate_colour(xyz, rgb, seen.copy())
        # points with no colour near them at all: grey by height, so the shape still reads
        grey = ~seen & ~filled
        if grey.any():
            z = xyz[grey, 2]
            lo, hi = np.percentile(z, [2, 98]) if len(z) > 10 else (z.min(), z.max() + 1e-6)
            g = 80 + 120 * np.clip((z - lo) / max(hi - lo, 1e-6), 0, 1)
            rgb[grey] = g[:, None]
        rgb8 = np.clip(rgb, 0, 255).astype(np.uint32)
        packed = (rgb8[:, 0] << 16) | (rgb8[:, 1] << 8) | rgb8[:, 2]
        body = np.zeros(len(xyz), dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4'), ('rgb', 'f4')])
        body['x'], body['y'], body['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        body['rgb'] = packed.view(np.float32)
        os.makedirs(self.run_dir, exist_ok=True)
        path = os.path.join(self.run_dir, 'dense_map.pcd')
        hdr = ('# .PCD v0.7 - dense coloured map (dense_map.py), frame start_area\nVERSION 0.7\n'
               'FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
               f'WIDTH {len(body)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(body)}\nDATA binary\n')
        with open(path + '.tmp', 'wb') as f:
            f.write(hdr.encode())
            f.write(body.tobytes())
        os.replace(path + '.tmp', path)
        corr = np.array(corr)
        meta = {
            'frame': 'start_area', 'voxel_m': self.voxel, 'points': int(len(xyz)),
            'coloured_fraction': float(seen.mean()),
            'colour_filled_fraction': float(filled.mean()),
            'lidar_scans': self.scans, 'coloured_scans': self.coloured_scans,
            'depth_frames': self.depth_frames, 'camera_points_raw': int(sum(s.cam for s in subs)),
            'submaps': len(subs), 'keyframes': len(self.kf),
            'loop_closure': bool(self.kf),
            'correction_m': {'mean': float(corr.mean()), 'max': float(corr.max()),
                             'p95': float(np.percentile(corr, 95))},
            'start_pose_in_area': [float(self.T_area_map[0, 3]), float(self.T_area_map[1, 3]),
                                   math.degrees(math.atan2(self.T_area_map[1, 0], self.T_area_map[0, 0]))],
            'ranges_m': {'lidar': self.max_range, 'colour': self.colour_range, 'depth': self.depth_range},
            'saved': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        with open(os.path.join(self.run_dir, 'dense_map.json.tmp'), 'w') as f:
            json.dump(meta, f, indent=1)
        os.replace(os.path.join(self.run_dir, 'dense_map.json.tmp'), os.path.join(self.run_dir, 'dense_map.json'))
        self.get_logger().info(
            f'{why}: {len(xyz)} points ({100 * meta["coloured_fraction"]:.0f} % camera colour, '
            f'{100 * meta["colour_filled_fraction"]:.0f} % filled from neighbours), '
            f'{len(subs)} submaps, PGO correction max {corr.max():.2f} m -> {path} '
            f'[{time.time() - t0:.1f} s]')


def main():
    rclpy.init()
    node = DenseMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError as e:
        # Ctrl+C can invalidate a subscription mid-take ("Unable to convert call
        # argument"); that must never cost the final save.
        print(f'dense_map: spin stopped ({e}); saving anyway', flush=True)
    finally:
        node.save('final')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
