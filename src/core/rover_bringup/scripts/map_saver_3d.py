#!/usr/bin/env python3
"""map_saver_3d -- save the 3-D map of EVERY run into its own folder.

Started by real_bringup / slam with the lidar stack. One folder per launch:

    ~/rover_maps/2026-10-01_12-30-05/
        map.pcd            the 3-D map (binary PCD: x y z intensity)
        trajectory.tum     the rover's path (TUM: t x y z qx qy qz qw)
        info.txt           source topic, frame, points, start/end time

Written on Ctrl+C (SIGINT/SIGTERM from the launch) and autosaved every
`autosave_s` while running, so a crash or power cut keeps the last copy.
Files are written atomically (tmp + rename): never a half-written map.

mode:=latest      the topic already carries the WHOLE map (SC-PGO /aft_pgo_map,
                  loop-closure corrected, republished every 10 s) - keep the
                  newest one. The default.
mode:=accumulate  the topic carries single scans (FAST-LIO /cloud_registered,
                  odom frame) - voxel-accumulate them. Used when loop closure
                  is off.
"""
import os
import signal
import time

import numpy as np
import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

STOP = False


def _on_signal(signum, _frame):
    global STOP
    STOP = True


def write_pcd(path, pts):
    """pts: (N, 4) float32 x y z intensity -> binary PCD, atomically."""
    pts = np.ascontiguousarray(pts, dtype=np.float32)
    n = len(pts)
    header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
              "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
              f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(pts.tobytes())
    os.replace(tmp, path)


class MapSaver(Node):
    def __init__(self):
        super().__init__("map_saver_3d")
        p = self.declare_parameter
        self.map_topic = p("map_topic", "/aft_pgo_map").value
        self.path_topic = p("path_topic", "/aft_pgo_path").value
        self.mode = p("mode", "latest").value
        self.voxel = float(p("voxel", 0.10).value)
        self.autosave_s = float(p("autosave_s", 60.0).value)
        root = os.path.expanduser(p("out_dir", "~/rover_maps").value)
        # run_dir: an exact folder (a mission run shares it with dense_map and
        # the cube detector); otherwise <out_dir>/<date_time>.
        run_dir = os.path.expanduser(p("run_dir", "").value)
        self.dir = run_dir or os.path.join(root, time.strftime("%Y-%m-%d_%H-%M-%S"))
        os.makedirs(self.dir, exist_ok=True)
        self.t_start = time.time()
        self.frame = ""
        self.pts = None                 # the map: (N,4) x y z intensity
        self.buf = []                   # accumulate: scans not merged yet
        self.path = None
        self.dirty = False
        self.n_msgs = 0
        self.create_subscription(PointCloud2, self.map_topic, self.on_cloud, 2)
        self.create_subscription(Path, self.path_topic, self.on_path, 2)
        self.create_timer(self.autosave_s, lambda: self.save("autosave"))
        self.get_logger().info(
            f"saving this run's 3-D map to {self.dir} (map.pcd, trajectory.tum) on Ctrl+C and "
            f"every {self.autosave_s:.0f} s · source {self.map_topic} [{self.mode}]")

    def _xyzi(self, msg):
        names = [f.name for f in msg.fields]
        fields = ("x", "y", "z", "intensity") if "intensity" in names else ("x", "y", "z")
        a = pc2.read_points_numpy(msg, field_names=fields, skip_nans=True).astype(np.float32)
        if a.shape[1] == 3:
            a = np.hstack([a, np.zeros((len(a), 1), np.float32)])
        return a

    def on_cloud(self, msg):
        a = self._xyzi(msg)
        self.frame = msg.header.frame_id
        self.n_msgs += 1
        if self.mode == "accumulate":
            self.buf.append(a)
            if len(self.buf) >= 20:
                self._merge()
        else:
            self.pts = a
        self.dirty = True

    def _merge(self):
        """Fold buffered scans into the map, one point per voxel (vectorised)."""
        if not self.buf:
            return
        parts = ([self.pts] if self.pts is not None else []) + self.buf
        self.buf = []
        a = np.vstack(parts)
        _, first = np.unique(np.floor(a[:, :3] / self.voxel).astype(np.int64), axis=0,
                             return_index=True)
        self.pts = a[np.sort(first)]

    def on_path(self, msg):
        self.path = msg

    def save(self, why):
        if not self.dirty and why == "autosave":
            return
        if self.mode == "accumulate":
            self._merge()
        pts = self.pts
        if pts is None or len(pts) == 0:
            self.get_logger().warn(f"{why}: no map received on {self.map_topic} yet - nothing saved")
            return
        write_pcd(os.path.join(self.dir, "map.pcd"), pts)
        if self.path is not None and self.path.poses:
            tmp = os.path.join(self.dir, "trajectory.tum.tmp")
            with open(tmp, "w") as f:
                for ps in self.path.poses:
                    t = ps.header.stamp.sec + ps.header.stamp.nanosec * 1e-9
                    q, o = ps.pose.orientation, ps.pose.position
                    f.write(f"{t:.6f} {o.x:.4f} {o.y:.4f} {o.z:.4f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n")
            os.replace(tmp, os.path.join(self.dir, "trajectory.tum"))
        with open(os.path.join(self.dir, "info.txt"), "w") as f:
            f.write(f"source: {self.map_topic} ({self.mode})\nframe: {self.frame}\n"
                    f"points: {len(pts)}\nmap messages: {self.n_msgs}\n"
                    f"poses: {len(self.path.poses) if self.path else 0}\n"
                    f"started: {time.ctime(self.t_start)}\nsaved: {time.ctime()} ({why})\n")
        self.dirty = False
        self.get_logger().info(f"{why}: map saved - {len(pts)} points -> {self.dir}/map.pcd")


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    node = MapSaver()
    try:
        while rclpy.ok() and not STOP:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.save("final (Ctrl+C)")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
