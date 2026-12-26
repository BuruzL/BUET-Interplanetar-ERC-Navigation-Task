#!/usr/bin/env python3
"""system_monitor -- one readable status report for the whole rover stack.

Started by real_bringup.launch.py. In the launch terminal it prints:

  * a start-up banner with the essential parameters (DDS, CAN, lidar network,
    localisation mode, FAST-LIO / Nav2 / terrain tuning, GUI address), read
    from the same files the nodes use;
  * a line the moment each subsystem comes up or goes away
    ("✔ LIVOX CONNECTED", "✔ ZED 2i STARTED", "✘ LIVOX LOST ..."), with a hint
    of what to check when something is missing past its start-up grace time;
  * every ERROR (and, de-duplicated, WARN) that any node logs to /rosout,
    in one place, with a hint for the common ones;
  * a compact status table every `report_period` seconds.

High-rate sensor topics are counted with raw subscriptions (no
deserialisation), so watching them costs next to nothing.
"""
import json
import os
import re
import subprocess
import time
import xml.etree.ElementTree as ET

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy

from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Imu, PointCloud2
import tf2_ros

# ── terminal styling ─────────────────────────────────────────────────────────
G, R, Y, C, B, D, X = "\033[32m", "\033[31m", "\033[33m", "\033[36m", "\033[1m", "\033[2m", "\033[0m"
OK, BAD, WARN, WAIT = f"{G}✔{X}", f"{R}✘{X}", f"{Y}⚠{X}", f"{D}…{X}"

# /rosout message -> what to check. First match wins.
HINTS = [
    (r"REFUSING to open the CAN bus", "wheel-control.service owns can0: sudo systemctl stop wheel-control.service"),
    (r"failed to create domain|failed to increase socket receive buffer",
     "DDS: net.core.rmem_max must be >= 16 MB (/etc/sysctl.d/60-zed-buffers.conf) and CYCLONEDDS_URI valid"),
    (r"Failed (loading|to configure) controller|already loaded",
     "a second controller_manager is running: tools/kill_stack.sh, then launch once"),
    (r"No Effective Points", "FAST-LIO lost scan matching: rover moved during init? DDS lag? restart standing still"),
    (r"No point, skip this scan", "lidar scan empty (normal for a few scans at start-up)"),
    (r"Failed to meet update rate", "EKF overloaded (CPU) - harmless unless it persists"),
    (r"extrapolation into the (past|future)|Lookup would require", "TF timing: usually start-up only"),
    (r"CAN.*(tx|transmit).*(fail|full)|Transmit buffer full|no reply|offline",
     "motor not answering: 24 V on? CAN wiring / termination? candump can0"),
    (r"E-STOP LATCHED", "normal while the GUI is disabled - press Enable to drive"),
    (r"(?i)camera.*(not (detected|found|available))|no camera|CAMERA_NOT_DETECTED|Error opening camera",
     "ZED 2i not detected: USB cable (USB3 port), lsusb | grep 2b03, /usr/local/zed/tools/ZED_Diagnostic"),
    (r"(?i)livox|lds lidar|bind.*56", "Livox: lidar IP 192.168.1.117 / host 192.168.1.2 in MID360_config.json; "
     "only ONE Livox driver may run; ping 192.168.1.117"),
    (r"(?i)inflation layer either not found", "Nav2 planner note about inflation radius - harmless"),
]


def hint_for(text):
    for pat, h in HINTS:
        if re.search(pat, text):
            return h
    return ""


class Rate:
    """Messages per second over a sliding window, plus time of the last one."""
    def __init__(self, window=3.0):
        self.w = window
        self.t = []

    def tick(self, *_):
        now = time.monotonic()
        self.t.append(now)
        while self.t and now - self.t[0] > self.w:
            self.t.pop(0)

    def hz(self):
        now = time.monotonic()
        while self.t and now - self.t[0] > self.w:
            self.t.pop(0)
        return len(self.t) / self.w

    def age(self):
        return None if not self.t else time.monotonic() - self.t[-1]


class Check:
    """One subsystem: expected or not, a start-up grace time, current state."""
    def __init__(self, name, enabled, grace):
        self.name, self.enabled, self.grace = name, enabled, grace
        self.state = None            # None (never judged), "ok", "bad"
        self.detail = ""


class SystemMonitor(Node):
    def __init__(self):
        super().__init__("system_monitor")
        p = self.declare_parameter
        self.cfg = {
            "lidar": p("lidar", True).value, "zed": p("zed", True).value,
            "drivetrain": p("drivetrain", True).value, "ekf": p("ekf", True).value,
            "wheel_odometry": p("wheel_odometry", True).value,
            "loop_closure": p("loop_closure", True).value, "navigation": p("navigation", True).value,
            "mapping": p("mapping", True).value, "gui": p("gui", True).value,
            "gui_port": str(p("gui_port", "auto").value), "can_interface": p("can_interface", "can0").value,
            "mock": p("use_mock_hardware", False).value, "zed_name": p("zed_name", "zed2i").value,
            "localization": p("localization", "lidar").value,
            "nav_stack": p("nav_stack", "terrain").value,
        }
        self.period = float(p("report_period", 15.0).value)
        self.show_warn = bool(p("show_warnings", True).value)
        self.t0 = time.monotonic()

        c = self.cfg
        lid = c["localization"] == "lidar"
        self.checks = {
            "LIVOX": Check("LIVOX", c["lidar"] and lid, 15),
            "ZED 2i": Check("ZED 2i", c["zed"], 30),
            "DRIVETRAIN": Check("DRIVETRAIN", c["drivetrain"], 12),
            "FAST-LIO": Check("FAST-LIO", lid, 25),
            "TF": Check("TF", True, 30),
            "FASTDEM": Check("FASTDEM", c["mapping"] and lid and c["nav_stack"] == "terrain", 35),
            "GROUND SEG": Check("GROUND SEG", lid and c["nav_stack"] == "ground", 35),
            "NAV2": Check("NAV2", c["navigation"], 50),
        }
        self.zed_odom = Rate()
        self.create_subscription(Odometry, f"/{c['zed_name']}/zed_node/odom", self.zed_odom.tick,
                                 qos_profile_sensor_data, raw=True)

        self.lidar, self.imu = Rate(), Rate()
        self.zed_img, self.zed_imu = Rate(), Rate()
        self.odom = Rate()
        self.gridmap = Rate()
        self.groundseg = Rate()
        self.last_odom = None
        self.odom_lag = None
        self.jump_t = 0.0
        self.controllers, self.hardware = {}, {}
        self.motors = {}
        self.nav_states = {}
        self.zed_sub = None
        self.log_seen = {}

        # sensors: raw = no deserialisation
        livox_msg = _raw_type("livox_ros_driver2/msg/CustomMsg")
        if livox_msg is not None:
            self.create_subscription(livox_msg, "/livox/lidar", self.lidar.tick,
                                     qos_profile_sensor_data, raw=True)
        self.create_subscription(Imu, "/livox/imu", self.imu.tick, qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, "/Odometry", self._on_odom, 10)
        gm = _raw_type("grid_map_msgs/msg/GridMap")
        if gm:
            self.create_subscription(gm, "/fastdem/postprocess/gridmap", self.gridmap.tick, 5, raw=True)
        if c["nav_stack"] == "ground":
            self.create_subscription(PointCloud2, "/ground_segmentation/obstacle_points",
                                     self.groundseg.tick, 5, raw=True)
        self.create_subscription(DiagnosticArray, "/swervecontrol/telemetry", self._on_tel, 5)
        self.create_subscription(Log, "/rosout", self._on_log,
                                 QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.VOLATILE))

        self.cli_ctrl = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.cli_hw = self.create_client(ListHardwareComponents, "/controller_manager/list_hardware_components")
        self.nav_cli = {n: self.create_client(GetState, f"/{n}/get_state")
                        for n in ("bt_navigator", "controller_server", "planner_server")}
        # TF is SAMPLED, not followed: a permanent listener decoded every /tf
        # message (100+ Hz) in Python - most of this node's ~55 % CPU, on a
        # Jetson where FAST-LIO was being starved. Every 10 s: listen 1.5 s,
        # record which transforms exist, unsubscribe.
        self.tf_buf, self.tf_lis = None, None
        self.tf_cache = {}
        self.create_timer(10.0, self._tf_window_open)
        self._tf_window_open()

        self.banner()
        self.create_timer(1.0, self._evaluate)
        self.create_timer(2.0, self._poll_services)
        self.create_timer(self.period, self._report)

    # ── banner ───────────────────────────────────────────────────────────────
    def banner(self):
        c = self.cfg
        L = []
        L.append(f"{B}{C}══════════════ ARCh ROVER · real_bringup ══════════════{X}")
        dom = os.environ.get("ROS_DOMAIN_ID", "0")
        rmw = os.environ.get("RMW_IMPLEMENTATION", "(default)")
        uri = os.environ.get("CYCLONEDDS_URI", "")
        mc = _cyclone_multicast(uri)
        rmem = _read("/proc/sys/net/core/rmem_max")
        L.append(f" DDS      ROS_DOMAIN_ID {dom} · {rmw} · AllowMulticast "
                 f"{(G if mc == 'spdp' else R) + str(mc) + X}"
                 f" · rmem_max {(G if rmem and int(rmem) >= 16777216 else R) + str(rmem) + X}")
        svc = _svc_state("wheel-control.service")
        note = " (being stopped by the drivetrain stage)" if svc == "active" and not c["mock"] else ""
        L.append(f" CAN      {c['can_interface']} · {'MOCK hardware' if c['mock'] else 'real steadywin_hardware'}"
                 f" · wheel-control.service {(Y if svc == 'active' and not c['mock'] else G) + svc + note + X}")
        lid = _livox_net()
        L.append(f" LIDAR    {'Mid-360 ' + lid if c['lidar'] else 'not started here (lidar:=false)'}")
        link = _host_link(_livox_host_ip())
        if link:
            L.append(f"          {link}")
        L.append(f" ZED      {c['zed_name'] + ' (zed_wrapper, own TF/URDF off)' if c['zed'] else 'off (zed:=false)'}")
        if c["localization"] == "zed":
            L.append(f" LOCALISE {B}ZED 2i + RTAB-Map{X} (nav:=zed): ZED odom → base_footprint · "
                     "RTAB-Map map → odom (3-D map, loop closure) · /scan from depth · Nav2 forward-only "
                     "(nav2_params_zed.yaml) · no FAST-LIO / SC-PGO / FastDEM")
        else:
            mode = ("FAST-LIO only (ekf:=false; FAST-LIO publishes odom→base_footprint)" if not c["ekf"] else
                    "EKF + FAST-LIO" + (" + wheel odometry" if c["wheel_odometry"] else " + gyro (no wheel odometry)"))
            L.append(f" LOCALISE {B}lidar{X} (nav:=gseg|fdem): {mode} · loop closure "
                     f"{'on' if c['loop_closure'] else 'off'} · ZED = camera only (tracking OFF)")
        fl = _fastlio_params()
        if fl:
            L.append(f" FAST-LIO blind {fl.get('blind')} m · filter surf/map {fl.get('surf')}/{fl.get('map')} m · "
                     f"max_iter {fl.get('iter')} · det_range {fl.get('range')} m · acc/gyr cov {fl.get('acc')}/{fl.get('gyr')}")
        ground = c["localization"] == "lidar" and c["nav_stack"] == "ground"
        nv = _nav2_params({"zed": "nav2_params_zed.yaml"}.get(
            c["localization"], "nav2_params_ground.yaml" if ground else "nav2_params_terrain.yaml"))
        if nv:
            L.append(f" NAV2     {'on' if c['navigation'] else 'OFF'} ({nv['file']}) · footprint {nv['fp']} + pad "
                     f"{nv['pad']} · inflation {nv['infl']} m · {nv['ctrl']} · {nv['planner']}")
            if "slope" in nv:
                L.append(f" TERRAIN  slope {nv['slope']}° · step {nv['step']} m · roughness {nv['rough']} m"
                         f" → lethal · self filter box in cloud_downsample")
            if "clear" in nv:
                L.append(f" GROUND   {B}nav:=gseg{X}: GSeg3D ground segmentation → ground consistency "
                         f"layer · obstacles {nv['clear']}–{nv['height']} m above ground · no FastDEM")
        port = c['gui_port'] if c['gui_port'] != 'auto' else "8080 (8081 if the standalone GUI still holds 8080)"
        L.append(f" GUI      {'http://<jetson-ip>:' + port + '  (Enable to drive)' if c['gui'] else 'off'}")
        L.append(f" {D}Keep the rover still ~10 s while FAST-LIO initialises. Status every {self.period:.0f} s; "
                 f"errors from every node appear here.{X}")
        L.append(f"{B}{C}══════════════════════════════════════════════════════{X}")
        print("\n".join(L), flush=True)

    # ── callbacks ────────────────────────────────────────────────────────────
    def _on_odom(self, m):
        self.odom.tick()
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.odom_lag = time.time() - st
        p = m.pose.pose.position
        if self.last_odom is not None:
            dx = ((p.x - self.last_odom[0]) ** 2 + (p.y - self.last_odom[1]) ** 2 +
                  (p.z - self.last_odom[2]) ** 2) ** 0.5
            if dx > 0.5 and time.monotonic() - self.jump_t > 5:
                self.jump_t = time.monotonic()
                self.say(f"{WARN} {Y}FAST-LIO pose jumped {dx:.2f} m in one step{X} — "
                         "localisation may be diverging (lag? rover moved during init?)")
        self.last_odom = (p.x, p.y, p.z)

    def _on_tel(self, msg):
        for st in msg.status:
            kv = {k.key: k.value for k in st.values}
            try:
                online = float(kv.get("online", 0)) > 0.5
            except ValueError:
                online = False
            prev = self.motors.get(st.name)
            self.motors[st.name] = {"online": online, "msg": st.message,
                                    "fault": kv.get("fault_code", "0"), "V": kv.get("voltage_V", "")}
            if prev is not None and prev["online"] and not online:
                self.say(f"{BAD} {R}MOTOR {st.name} (CAN {st.hardware_id}) went OFFLINE{X} → "
                         "24 V / CAN cable / driver fault")
            if prev is not None and not prev["online"] and online:
                self.say(f"{OK} motor {st.name} back online")
            lvl = st.level if isinstance(st.level, int) else int.from_bytes(st.level, "little")
            if lvl >= 2 and (prev is None or prev["msg"] != st.message):
                self.say(f"{BAD} {R}MOTOR FAULT {st.name}: {st.message}{X}")

    def _on_log(self, m: Log):
        if m.name in ("system_monitor",) or m.level < (30 if self.show_warn else 40):
            return
        key = (m.name, m.msg[:120])
        now = time.monotonic()
        first, count = self.log_seen.get(key, (0.0, 0))
        if now - first < 30.0:
            self.log_seen[key] = (first, count + 1)
            return                                        # repeated within 30 s
        if count > 1:
            self.say(f"{D}   (previous message from {m.name} repeated {count - 1}×){X}")
        self.log_seen[key] = (now, 1)
        tag = f"{R}{B}ERROR{X}" if m.level >= 40 else f"{Y}WARN{X}"
        h = hint_for(m.msg)
        self.say(f"{BAD if m.level >= 40 else WARN} {tag} [{m.name}] {m.msg.strip()[:300]}"
                 + (f"\n      {C}→ {h}{X}" if h else ""))

    # ── polling ──────────────────────────────────────────────────────────────
    def _poll_services(self):
        if self.cli_ctrl.service_is_ready():
            self.cli_ctrl.call_async(ListControllers.Request()).add_done_callback(
                lambda f: setattr(self, "controllers", {c.name: c.state for c in f.result().controller})
                if f.result() else None)
        else:
            self.controllers = {}
        if self.cli_hw.service_is_ready():
            self.cli_hw.call_async(ListHardwareComponents.Request()).add_done_callback(
                lambda f: setattr(self, "hardware", {c.name: c.state.label for c in f.result().component})
                if f.result() else None)
        else:
            self.hardware = {}
        for name, cli in self.nav_cli.items():
            if cli.service_is_ready():
                cli.call_async(GetState.Request()).add_done_callback(
                    lambda f, n=name: self.nav_states.__setitem__(n, f.result().current_state.label)
                    if f.result() else None)
            else:
                self.nav_states.pop(name, None)
        if self.zed_sub is None and self.cfg["zed"]:
            self._discover_zed()

    def _discover_zed(self):
        ns = f"/{self.cfg['zed_name']}/"
        for name, types in self.get_topic_names_and_types():
            if not name.startswith(ns):
                continue
            # camera_info, not the image: same rate, a few hundred bytes instead
            # of ~3.6 MB per frame (the image cost this node ~70 % of a core and
            # made the ZED produce raw frames nobody else needed)
            if "sensor_msgs/msg/CameraInfo" in types and name.endswith("rect/camera_info") \
                    and ("left" in name or "rgb" in name) and self.zed_sub is None:
                self.zed_sub = self.create_subscription(CameraInfo, name, self.zed_img.tick,
                                                        qos_profile_sensor_data, raw=True)
                self.zed_topic = name
            if name.endswith("/imu/data") and "sensor_msgs/msg/Imu" in types:
                self.create_subscription(Imu, name, self.zed_imu.tick, qos_profile_sensor_data, raw=True)

    # ── evaluation ───────────────────────────────────────────────────────────
    def _tf_window_open(self):
        if self.tf_lis is not None:
            return
        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self, spin_thread=False)
        self._tf_close_timer = self.create_timer(1.5, self._tf_window_close)

    def _tf_window_close(self):
        self._tf_close_timer.cancel()
        self.destroy_timer(self._tf_close_timer)
        for a, b in (("odom", "base_footprint"), ("map", "odom")):
            try:
                self.tf_cache[(a, b)] = self.tf_buf.can_transform(a, b, rclpy.time.Time())
            except Exception:  # noqa: BLE001
                self.tf_cache[(a, b)] = False
        try:
            self.tf_lis.unregister()
        except Exception:  # noqa: BLE001
            for sub in (getattr(self.tf_lis, "tf_sub", None), getattr(self.tf_lis, "tf_static_sub", None)):
                if sub is not None:
                    self.destroy_subscription(sub)
        self.tf_lis, self.tf_buf = None, None

    def _tf_ok(self, a, b):
        return self.tf_cache.get((a, b), False)

    def _judge(self):
        """-> {check: (ok: bool|None, detail)}  None = not expected / still starting."""
        out = {}
        up = time.monotonic() - self.t0
        c = self.cfg

        lh, ih = self.lidar.hz(), self.imu.hz()
        out["LIVOX"] = (lh > 5 and ih > 100,
                        f"lidar {lh:.1f} Hz · imu {ih:.0f} Hz" if lh or ih else
                        "no /livox/lidar · /livox/imu → power, Ethernet (enP8p1s0 192.168.1.2), "
                        "ping 192.168.1.117, only ONE driver")

        if self.zed_sub is None:
            out["ZED 2i"] = (False, "no ZED image topic yet → camera on USB3? lsusb | grep 2b03; "
                                    "zed_wrapper log above")
        else:
            zh = self.zed_img.hz()
            zo = self.zed_odom.hz()
            trk = (f" · tracking odom {zo:.0f} Hz" if zo > 0 else f" · {R}tracking: no odom{X}") \
                if c["localization"] == "zed" else " · tracking off (camera only)"
            ok = zh > 1 and (zo > 1 or c["localization"] != "zed")
            out["ZED 2i"] = (ok, f"{self.zed_topic} {zh:.1f} Hz · imu {self.zed_imu.hz():.0f} Hz{trk}"
                             if zh > 1 else f"{self.zed_topic} silent → camera unplugged / SDK error")

        hw = next(iter(self.hardware.items()), None)
        sdc = self.controllers.get("swerve_drive_controller")
        n_on = sum(1 for m in self.motors.values() if m["online"])
        n_all = len(self.motors) or 8
        latched = any(m["msg"] == "e-stop" for m in self.motors.values())
        if not self.controllers:
            out["DRIVETRAIN"] = (False, "controller_manager not reachable → drivetrain launch failed? "
                                        "(wheel-control.service? second controller_manager?)")
        else:
            active = [n for n, s in self.controllers.items() if s == "active"]
            ok = bool(hw and hw[1] == "active") and bool(active) and (c["mock"] or n_on == n_all)
            out["DRIVETRAIN"] = (ok, f"{hw[0] if hw else 'no hw'} {hw[1] if hw else ''} · active: {', '.join(active)}"
                                 + ("" if c["mock"] else f" · motors {n_on}/{n_all} online"
                                    + (f" · {R}no CAN replies → motor power / kill switch off, or "
                                       f"CAN wiring (ip -s link show can0){X}" if n_on == 0 else
                                       f" · {Y}release LATCHED (GUI disabled){X}" if latched else
                                       f" · {G}motors driven{X}")))

        lidar_ok = lh > 5 and ih > 100
        cause = f" {Y}(root cause: LIVOX down — no lidar data){X}" if not lidar_ok else ""
        oh = self.odom.hz()
        if oh > 5:
            lag = f" · lag {self.odom_lag * 1000:.0f} ms" if self.odom_lag is not None else ""
            pos = f" · pose ({self.last_odom[0]:+.2f}, {self.last_odom[1]:+.2f}, {self.last_odom[2]:+.2f})" \
                if self.last_odom else ""
            slow = self.odom_lag is not None and self.odom_lag > 0.5
            out["FAST-LIO"] = (not slow, f"/Odometry {oh:.1f} Hz{lag}{pos}"
                               + (f" {R}(lagging: DDS congestion / CPU){X}" if slow else ""))
        else:
            out["FAST-LIO"] = (False, ("no /Odometry" + cause) if cause else
                               "no /Odometry → FAST-LIO crashed or not started? (see errors above)")

        o2b = self._tf_ok("odom", "base_footprint")
        m2o = self._tf_ok("map", "odom")
        want_map = c["loop_closure"] or c["localization"] == "zed"
        if c["localization"] == "zed" and not o2b:
            cause = f" {Y}(ZED tracking not publishing TF yet — ZED connected? pos_tracking on?){X}"
        elif c["localization"] == "zed" and not m2o:
            cause = f" {Y}(map → odom comes from RTAB-Map — started? enough visual features?){X}"
        out["TF"] = (o2b and (m2o or not want_map),
                     f"odom→base_footprint {'✔' if o2b else '✘'} · map→odom {'✔' if m2o else ('✘' if want_map else '–')}"
                     + ("" if o2b else (cause or " → FAST-LIO (ekf:=false) or EKF not publishing")))

        gh = self.gridmap.hz()
        out["FASTDEM"] = (gh > 2, f"gridmap {gh:.1f} Hz" if gh else (
            "no /fastdem/postprocess/gridmap" + cause if cause else
            "no /fastdem/postprocess/gridmap → cloud_downsample / FastDEM running?"))

        sh = self.groundseg.hz()
        out["GROUND SEG"] = (sh > 2, f"obstacle points {sh:.1f} Hz" if sh else (
            "no /ground_segmentation/obstacle_points" + cause if cause else
            "no /ground_segmentation/obstacle_points → ground_segmentation running? "
            "/cloud_registered_body (FAST-LIO) publishing?"))

        if self.nav_states:
            bad = [f"{n} {s}" for n, s in self.nav_states.items() if s != "active"]
            out["NAV2"] = (not bad and len(self.nav_states) == 3,
                           "bt_navigator · planner · controller active" if not bad else ", ".join(bad))
        else:
            out["NAV2"] = (False, "Nav2 not up (starts ~24 s after launch)")
        return out, up

    def _evaluate(self):
        res, up = self._judge()
        for name, (ok, detail) in res.items():
            ch = self.checks[name]
            if not ch.enabled:
                continue
            ch.detail = detail
            if ok and ch.state != "ok":
                label = {"LIVOX": "LIVOX CONNECTED", "ZED 2i": "ZED 2i STARTED",
                         "DRIVETRAIN": "DRIVETRAIN UP", "FAST-LIO": "FAST-LIO RUNNING",
                         "TF": "TF TREE COMPLETE", "FASTDEM": "FASTDEM MAPPING",
                         "GROUND SEG": "GROUND SEGMENTATION RUNNING",
                         "NAV2": "NAV2 ACTIVE"}[name]
                self.say(f"{OK} {G}{B}{label}{X} — {detail}")
                ch.state = "ok"
            elif not ok:
                if ch.state == "ok":
                    self.say(f"{BAD} {R}{B}{name} LOST{X} — {detail}")
                    ch.state = "bad"
                elif ch.state is None and up > ch.grace:
                    self.say(f"{BAD} {R}{B}{name} NOT UP after {ch.grace} s{X} — {detail}")
                    ch.state = "bad"

    def _report(self):
        res, up = self._judge()
        lines = [f"{C}──── status {time.strftime('%H:%M:%S')} · up {up:.0f} s ────{X}"]
        for name, (ok, detail) in res.items():
            ch = self.checks[name]
            if not ch.enabled:
                lines.append(f" {D}–  {name:<10} disabled{X}")
                continue
            mark = OK if ok else (WAIT if up < ch.grace else BAD)
            lines.append(f" {mark} {name:<10} {detail}")
        self.say("\n".join(lines))

    @staticmethod
    def say(text):
        print(text, flush=True)


# ── helpers ──────────────────────────────────────────────────────────────────
def _raw_type(name):
    try:
        pkg, _, typ = name.split("/")
        mod = __import__(f"{pkg}.msg", fromlist=[typ])
        return getattr(mod, typ)
    except Exception:  # noqa: BLE001
        return None


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def _svc_state(name):
    try:
        return subprocess.run(["systemctl", "is-active", name], capture_output=True,
                              text=True, timeout=2).stdout.strip() or "unknown"
    except Exception:  # noqa: BLE001
        return "unknown"


def _cyclone_multicast(uri):
    path = uri.replace("file://", "") if uri else ""
    try:
        root = ET.parse(os.path.expanduser(path)).getroot()
        for el in root.iter():
            if el.tag.endswith("AllowMulticast"):
                return (el.text or "").strip()
    except Exception:  # noqa: BLE001
        pass
    return "default(true)" if not path else "?"


def _livox_net():
    try:
        cfg = os.path.join(get_package_share_directory("livox_ros_driver2"), "config", "MID360_config.json")
        d = json.load(open(cfg))
        return (f"{d['lidar_configs'][0]['ip']} · host {d['MID360']['host_net_info']['point_data_ip']}"
                f" · xfer_format 1 (CustomMsg)")
    except Exception:  # noqa: BLE001
        return "(MID360_config.json not found)"


def _livox_host_ip():
    try:
        cfg = os.path.join(get_package_share_directory("livox_ros_driver2"), "config", "MID360_config.json")
        return json.load(open(cfg))["MID360"]["host_net_info"]["point_data_ip"]
    except Exception:  # noqa: BLE001
        return None


def _host_link(host_ip):
    """Is the host IP the lidar sends to actually on an interface with carrier?"""
    if not host_ip:
        return ""
    try:
        out = subprocess.run(["ip", "-o", "-4", "addr"], capture_output=True, text=True, timeout=2).stdout
        for line in out.splitlines():
            parts = line.split()
            if len(parts) > 3 and parts[3].split("/")[0] == host_ip:
                iface = parts[1]
                carrier = _read(f"/sys/class/net/{iface}/carrier") == "1"
                return (f"{G}✔ {host_ip} on {iface}, link up{X}" if carrier else
                        f"{R}✘ {host_ip} on {iface} but NO CARRIER → Ethernet cable / lidar power{X}")
        return (f"{R}✘ host IP {host_ip} is not on any interface → Ethernet cable unplugged or lidar "
                f"unpowered (NetworkManager profile 'Rover'){X}")
    except Exception:  # noqa: BLE001
        return ""


def _fastlio_params():
    try:
        y = yaml.safe_load(open(os.path.join(get_package_share_directory("fast_lio"), "config", "mid360.yaml")))
        p = y["/**"]["ros__parameters"]
        return {"blind": p["preprocess"]["blind"], "surf": p["filter_size_surf"], "map": p["filter_size_map"],
                "iter": p["max_iteration"], "range": p["mapping"]["det_range"],
                "acc": p["mapping"]["acc_cov"], "gyr": p["mapping"]["gyr_cov"]}
    except Exception:  # noqa: BLE001
        return None


def _nav2_params(name="nav2_params_ground.yaml"):
    try:
        y = yaml.safe_load(open(os.path.join(get_package_share_directory("rover_bringup"), "config", name)))
        lc = y["local_costmap"]["local_costmap"]["ros__parameters"]
        fp = y["controller_server"]["ros__parameters"]["FollowPath"]
        out = {"file": name, "fp": lc.get("footprint", lc.get("robot_radius")),
               "pad": lc.get("footprint_padding", 0.0),
               "infl": lc["inflation_layer"]["inflation_radius"],
               "planner": y["planner_server"]["ros__parameters"]["GridBased"]["plugin"].split("::")[-1]}
        if "MPPI" in fp["plugin"]:
            out["ctrl"] = f"MPPI vx≤{fp['vx_max']} vy≤{fp['vy_max']} wz≤{fp['wz_max']}"
        else:
            out["ctrl"] = (f"RPP {fp['desired_linear_vel']} m/s, spot turns "
                           f"{fp.get('rotate_to_heading_angular_vel')} rad/s")
        if "terrain_layer" in lc:
            t = lc["terrain_layer"]
            out.update(slope=t["max_slope_deg"], step=t["max_step_height"], rough=t["max_roughness"])
        if "ground_consistency" in lc:
            g = lc["ground_consistency"]
            out.update(clear=g["min_clearance"], height=g["robot_height"])
        return out
    except Exception:  # noqa: BLE001
        return None


def main():
    rclpy.init()
    node = SystemMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
