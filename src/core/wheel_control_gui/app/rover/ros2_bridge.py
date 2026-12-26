"""ros2_control backend: the ROS 2 side of the GUI.

With `--backend ros2_control` the GUI does not open can0 itself. The
drivetrain is ros2_control -- controller_manager + steadywin_hardware, which
owns the bus -- and this module is how the GUI drives and inspects it.

    Controller  --frames-->  RosBus (ros2_bus.py)  --joint cmds / services-->  ros2_control
    Controller  <-replies--  RosBus                <--joint_states/telemetry--  ros2_control

Two ways the wheels are driven, the "drive owner":

  ros   swerve_drive_controller is active. GUI inputs (pad, keys, RC) become
        geometry_msgs/Twist on /cmd_vel_web + /swerve_drive_controller/set_mode,
        through twist_mux like every other source, so /cmd_vel, Nav2 and
        teleop all drive the same way.            modes: swerve ackermann crab spin
  gui   manual_steer_controller + wheel_velocity_controller are active. The
        GUI's own kinematics run exactly as on direct CAN and RosBus forwards
        each steer position / drive speed as a joint command.
                                                   modes: diff manual test
The owner follows the mode automatically (override with set_owner()).

The GUI's safety chain stays the authority in both: while the GUI is disabled
or E-STOPped the hardware release (~/estop) is latched, so no cmd_vel from
anywhere moves a motor, and /e_stop (the twist_mux lock) mirrors the E-STOP.
"""
from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from action_msgs.srv import CancelGoal
from controller_manager_msgs.srv import (ListControllers, ListHardwareComponents,
                                         SwitchController)
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger

DRIVE_CONTROLLER = "swerve_drive_controller"
STEER_CONTROLLER = "manual_steer_controller"
WHEEL_CONTROLLER = "wheel_velocity_controller"
CM = "/controller_manager"

# GUI wheel name -> URDF joint prefix. The GUI says RL/RR, the URDF BL/BR.
URDF_WHEEL = {"FL": "FL", "FR": "FR", "RL": "BL", "RR": "BR"}
WHEELS = ("FL", "FR", "RL", "RR")
ROS_OWNED_MODES = {"swerve": "swerve", "ackermann": "ackermann",
                   "crab": "crab", "spin": "spot"}
GUI_OWNED_MODES = ("diff", "manual", "test")

# twist_mux inputs (rover_control/config/twist_mux.yaml), shown in the ROS 2 view.
MUX_INPUTS = [("cmd_vel_web", 110, "wheel_control_gui"), ("cmd_vel_joy", 100, "joystick"),
              ("cmd_vel_key", 90, "keyboard"), ("cmd_vel", 50, "/cmd_vel (scripts, ros2 topic pub)"),
              ("cmd_vel_nav", 10, "Nav2")]


@dataclass
class JointSpec:
    """One ros2_control joint, as declared in robot_description."""
    name: str
    can_id: int
    is_steer: bool
    invert: bool
    gear: float
    offset: float


def parse_ros2_control(urdf: str) -> Dict[int, JointSpec]:
    """CAN id -> joint, from the <ros2_control> block the hardware reads."""
    out: Dict[int, JointSpec] = {}
    try:
        root = ET.fromstring(urdf)
    except ET.ParseError:
        return out
    for rc in root.iter("ros2_control"):
        for j in rc.findall("joint"):
            p = {e.get("name"): (e.text or "").strip() for e in j.findall("param")}
            cmd = [c.get("name") for c in j.findall("command_interface")]
            if "can_id" not in p:
                continue
            out[int(p["can_id"])] = JointSpec(
                name=j.get("name"), can_id=int(p["can_id"]),
                is_steer="position" in cmd,
                invert=p.get("invert", "false").lower() == "true",
                gear=float(p.get("gear_ratio", 1.0) or 1.0),
                offset=float(p.get("offset_rad", 0.0) or 0.0))
    return out


def _finite(v):
    """NaN / inf -> None, recursively: JSON cannot carry them, and mock
    hardware reports NaN until a joint has been commanded."""
    if isinstance(v, float):
        return v if math.isfinite(v) else None
    if isinstance(v, dict):
        return {k: _finite(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_finite(x) for x in v]
    return v


def _num_or_none(v):
    return v if isinstance(v, (int, float)) and math.isfinite(v) else None


def _age(t: Optional[float]) -> Optional[float]:
    return None if not t else round(time.monotonic() - t, 2)


class _Rate:
    """Messages per second over the last few seconds."""
    def __init__(self):
        self.stamps: List[float] = []

    def tick(self):
        now = time.monotonic()
        self.stamps.append(now)
        while self.stamps and now - self.stamps[0] > 3.0:
            self.stamps.pop(0)

    @property
    def hz(self) -> float:
        if len(self.stamps) < 2:
            return 0.0
        span = time.monotonic() - self.stamps[0]
        return round(len(self.stamps) / max(span, 1e-3), 1)


class RosBridge(Node):
    def __init__(self, emit: Callable[[str, str], None], attach: bool = False,
                 mock: bool = False, can_interface: str = "can0"):
        super().__init__("wheel_control_gui")
        self.emit = emit
        self.attach = attach
        self.mock = mock
        self.can_interface = can_interface
        self.lock = threading.RLock()

        # ---- state seen from ROS -------------------------------------------
        self.joint_map: Dict[int, JointSpec] = {}
        self.joints: Dict[str, dict] = {}            # name -> pos, vel, t
        self.telemetry: Dict[str, dict] = {}         # joint -> KeyValues, t
        self.telemetry_topic = ""
        self.hw_node = ""
        self.controllers: List[dict] = []
        self.hardware: List[dict] = []
        self.cm_up = False
        self.cm_seen_t: Optional[float] = None
        self.current_mode = ""
        self.mux_out = None
        self.mux_out_t: Optional[float] = None
        self.mux_rate = _Rate()
        self.mux_inputs = {t: {"value": None, "t": None, "rate": _Rate()} for t, _, _ in MUX_INPUTS}
        self.estop_lock_seen: Optional[bool] = None
        self.odom = None
        self.joint_rate = _Rate()
        self.can_link: dict = {}
        self.wheel_control_service = ""

        # ---- what the GUI is doing ---------------------------------------
        self.owner_override: Optional[str] = None    # None = follow the mode
        self.owner = ""                              # "ros" | "gui" | "" (not yet)
        self.owner_wanted = ""
        self._switch_pending_since = 0.0
        self._switch_fail_t = 0.0
        self._last_mode_sent = ""
        self._mode_sent_t = 0.0
        self._twist_t = 0.0
        self._zeros_left = 0
        self._last_twist = [0.0, 0.0, 0.0]
        self._estop_state: Optional[bool] = None
        self._estop_pub_t = 0.0
        self.hw_release_latched: Optional[bool] = None
        # The GUI is enabled and not E-STOPped. The hardware release latch may
        # only be lifted while this is True (ros2_bus._update_release).
        self.gui_armed = False
        self.steer_cmd = [0.0] * 4                   # joint path, URDF radians
        self.wheel_cmd = [0.0] * 4                   # joint path, URDF rad/s
        self.steer_cmd_valid = False

        # ---- drivetrain process ------------------------------------------
        self.proc: Optional[subprocess.Popen] = None
        self.proc_log = os.path.expanduser("~/.local/state/wheel_control_gui/drivetrain.log")
        self.proc_exit: Optional[int] = None
        self.proc_mock = mock

        # ---- frontier exploration (rover_exploration) -----------------------
        self.explore_proc: Optional[subprocess.Popen] = None
        self.explore_log = os.path.expanduser("~/.local/state/wheel_control_gui/exploration.log")
        self.explore_status: Optional[dict] = None
        self.explore_status_t: Optional[float] = None
        self.explore_exit: Optional[int] = None
        self._explore_stopping = False
        self._idle_since: Optional[float] = None

        # ---- ROS interfaces ------------------------------------------------
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self._on_urdf, latched)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        self.create_subscription(String, f"/{DRIVE_CONTROLLER}/current_mode",
                                 self._on_mode, latched)
        self.create_subscription(Twist, f"/{DRIVE_CONTROLLER}/cmd_vel", self._on_mux_out, 20)
        # A Nav2 goal must not keep running while the GUI is disabled: the
        # moment someone pressed Enable the rover lurched toward it (a stale
        # RViz 2D-goal on 2026-10-01). Cancelled on disarm / while disarmed.
        self._nav_cancel_t = 0.0
        self.create_subscription(Twist, "/cmd_vel_nav", self._on_cmd_vel_nav, 5)
        self.create_subscription(Odometry, f"/{DRIVE_CONTROLLER}/odom", self._on_odom, 5)
        self.create_subscription(Bool, "/e_stop", self._on_estop_lock, 5)
        self.create_subscription(String, "/frontier_explorer/status",
                                 self._on_explore_status, latched)
        self.cli_nav_cancel = self.create_client(
            CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        for topic, _, _ in MUX_INPUTS:
            self.create_subscription(Twist, "/" + topic,
                                     lambda m, t=topic: self._on_mux_in(t, m), 10)

        self.pub_web = self.create_publisher(Twist, "/cmd_vel_web", 10)
        self.pub_mode = self.create_publisher(String, f"/{DRIVE_CONTROLLER}/set_mode", 1)
        self.pub_steer = self.create_publisher(Float64MultiArray, f"/{STEER_CONTROLLER}/commands", 10)
        self.pub_wheel = self.create_publisher(Float64MultiArray, f"/{WHEEL_CONTROLLER}/commands", 10)
        self.pub_estop = self.create_publisher(Bool, "/e_stop", 10)

        self.cli_list = self.create_client(ListControllers, f"{CM}/list_controllers")
        self.cli_hw = self.create_client(ListHardwareComponents, f"{CM}/list_hardware_components")
        self.cli_switch = self.create_client(SwitchController, f"{CM}/switch_controller")
        self.telemetry_sub = None
        self.hw_clients: Dict[str, object] = {}

        self.create_timer(1.0, self._poll_manager)
        self.create_timer(2.0, self._poll_system)

        self._executor = MultiThreadedExecutor(num_threads=3)
        self._executor.add_node(self)
        self._spin = threading.Thread(target=self._executor.spin, name="ros2", daemon=True)
        self._spin.start()

    # ================================================================ callbacks
    def _on_urdf(self, msg: String):
        jm = parse_ros2_control(msg.data)
        with self.lock:
            changed = jm != self.joint_map
            self.joint_map = jm
        if changed and jm:
            self.emit("info", "ros2_control joints: " + ", ".join(
                f"{s.name}=id{s.can_id}{'(inv)' if s.invert else ''}"
                for s in sorted(jm.values(), key=lambda s: s.can_id)))

    def _on_joints(self, msg: JointState):
        now = time.monotonic()
        with self.lock:
            for i, n in enumerate(msg.name):
                self.joints[n] = {
                    "pos": _num_or_none(msg.position[i]) if i < len(msg.position) else None,
                    "vel": _num_or_none(msg.velocity[i]) if i < len(msg.velocity) else None,
                    "t": now}
        self.joint_rate.tick()

    def _on_telemetry(self, msg: DiagnosticArray):
        now = time.monotonic()
        with self.lock:
            for st in msg.status:
                kv = {k.key: k.value for k in st.values}
                lvl = st.level
                kv["level"] = int.from_bytes(lvl, "little") if isinstance(lvl, bytes) else int(lvl)
                kv["message"] = st.message
                kv["t"] = now
                self.telemetry[st.name] = kv

    def _on_mode(self, msg: String):
        with self.lock:
            self.current_mode = msg.data

    def _on_mux_out(self, msg: Twist):
        with self.lock:
            self.mux_out = [msg.linear.x, msg.linear.y, msg.angular.z]
            self.mux_out_t = time.monotonic()
        self.mux_rate.tick()

    def _on_mux_in(self, topic: str, msg: Twist):
        with self.lock:
            d = self.mux_inputs[topic]
            d["value"] = [msg.linear.x, msg.linear.y, msg.angular.z]
            d["t"] = time.monotonic()
            d["rate"].tick()

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.odom = {"x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
                         "yaw_deg": math.degrees(yaw), "vx": msg.twist.twist.linear.x,
                         "vy": msg.twist.twist.linear.y, "wz": msg.twist.twist.angular.z,
                         "t": time.monotonic()}

    def _on_cmd_vel_nav(self, msg: Twist):
        if self.gui_armed:
            return
        if abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) < 1e-3:
            return
        self.cancel_nav_goals("the rover is disabled")

    def cancel_nav_goals(self, why: str):
        now = time.monotonic()
        if now - self._nav_cancel_t < 1.0 or not self.cli_nav_cancel.service_is_ready():
            return
        self._nav_cancel_t = now
        self.cli_nav_cancel.call_async(CancelGoal.Request())     # empty = cancel ALL goals
        self.emit("warn", f"Nav2 goal cancelled: {why} (press Enable, then send it again)")

    def _on_explore_status(self, msg: String):
        try:
            st = json.loads(msg.data)
        except ValueError:
            st = {"state": "?", "reason": msg.data}
        with self.lock:
            self.explore_status = st
            self.explore_status_t = time.monotonic()

    def _on_estop_lock(self, msg: Bool):
        with self.lock:
            self.estop_lock_seen = bool(msg.data)

    # ================================================================== polling
    def _poll_manager(self):
        if not self.cli_list.service_is_ready():
            with self.lock:
                self.cm_up = False
            self._check_proc()
            return
        self.cli_list.call_async(ListControllers.Request()).add_done_callback(self._got_ctrls)
        if self.cli_hw.service_is_ready():
            self.cli_hw.call_async(ListHardwareComponents.Request()).add_done_callback(self._got_hw)
        self._discover_hw_node()
        self._check_proc()
        self._check_explore()
        # A full graph query (every service of every node) - every 5 s, not 1:
        # with Nav2 + the lidar stack up it is a real cost on a loaded Jetson.
        self._nav2_poll_n = getattr(self, "_nav2_poll_n", 0) + 1
        if self._nav2_poll_n % 5 == 1:
            self.nav2_ready(refresh=True)

    def _got_ctrls(self, fut):
        r = fut.result()
        if r is None:
            return
        with self.lock:
            self.cm_up = True
            self.cm_seen_t = time.monotonic()
            self.controllers = [{"name": c.name, "state": c.state,
                                 "type": c.type.split("/")[-1],
                                 "claimed": list(c.claimed_interfaces)}
                                for c in r.controller]
            active = {c["name"] for c in self.controllers if c["state"] == "active"}
        # Work out who actually holds the wheels right now.
        if DRIVE_CONTROLLER in active:
            owner = "ros"
        elif STEER_CONTROLLER in active or WHEEL_CONTROLLER in active:
            owner = "gui"
        else:
            owner = "none"
        with self.lock:
            if owner != self.owner:
                if self.owner:
                    self.emit("info", f"drive owner -> {owner}")
                self.owner = owner

    def _got_hw(self, fut):
        r = fut.result()
        if r is None:
            return
        hw = []
        for c in r.component:
            hw.append({
                "name": c.name, "plugin": c.plugin_name, "state": c.state.label,
                "type": c.type,
                "command": [{"name": i.name, "available": i.is_available,
                             "claimed": i.is_claimed} for i in c.command_interfaces],
                "state_ifaces": [{"name": i.name, "available": i.is_available}
                                 for i in c.state_interfaces]})
        with self.lock:
            self.hardware = hw

    def _discover_hw_node(self):
        """The hardware node is named after the <ros2_control> tag, so find it
        by what it offers rather than hard-coding a name."""
        if self.telemetry_sub is None:
            for name, types in self.get_topic_names_and_types():
                if name.endswith("/telemetry") and "diagnostic_msgs/msg/DiagnosticArray" in types:
                    self.telemetry_sub = self.create_subscription(
                        DiagnosticArray, name, self._on_telemetry, 5)
                    with self.lock:
                        self.telemetry_topic = name
                    self.emit("info", f"motor telemetry: {name}")
                    break
        if not self.hw_node:
            for name, types in self.get_service_names_and_types():
                if name.endswith("/estop") and "std_srvs/srv/SetBool" in types:
                    node = name.rsplit("/", 1)[0]
                    with self.lock:
                        self.hw_node = node
                    self.hw_clients = {
                        "estop": self.create_client(SetBool, f"{node}/estop"),
                        "set_parameters": self.create_client(SetParameters, f"{node}/set_parameters"),
                        **{s: self.create_client(Trigger, f"{node}/{s}")
                           for s in ("zero_here", "capture_zero", "go_home",
                                     "clear_faults", "push_params")}}
                    self.emit("info", f"hardware node: {node}")
                    break

    def _poll_system(self):
        try:
            out = subprocess.run(["ip", "-details", "-json", "link", "show", self.can_interface],
                                 capture_output=True, text=True, timeout=2)
            info = json.loads(out.stdout)[0] if out.returncode == 0 and out.stdout else {}
            ci = info.get("linkinfo", {}).get("info_data", {})
            link = {"present": bool(info), "up": "UP" in info.get("flags", []),
                    "state": ci.get("state", ""),
                    "bitrate": ci.get("bittiming", {}).get("bitrate")}
        except Exception as e:  # noqa: BLE001
            link = {"present": False, "error": str(e)}
        try:
            svc = subprocess.run(["systemctl", "is-active", "wheel-control.service"],
                                 capture_output=True, text=True, timeout=2).stdout.strip()
        except Exception:  # noqa: BLE001
            svc = "unknown"
        with self.lock:
            self.can_link = link
            self.wheel_control_service = svc

    # ============================================================ hardware I/O
    def call_hw(self, service: str, data: Optional[bool] = None) -> bool:
        cli = self.hw_clients.get(service)
        if cli is None or not cli.service_is_ready():
            self.emit("warn", f"ros2_control: hardware service '{service}' not available"
                              + (" (mock hardware has none)" if self.proc_mock else ""))
            return False
        req = SetBool.Request(data=bool(data)) if service == "estop" else Trigger.Request()
        fut = cli.call_async(req)

        def done(f, s=service):
            r = f.result()
            if r is not None and not r.success:
                self.emit("warn", f"ros2_control {s}: {r.message or 'failed'}")
        fut.add_done_callback(done)
        return True

    def set_hw_params(self, values: Dict[str, float]):
        cli = self.hw_clients.get("set_parameters")
        if cli is None or not cli.service_is_ready() or not values:
            return False
        req = SetParameters.Request()
        req.parameters = [Parameter(k, value=float(v)).to_parameter_msg()
                          for k, v in values.items()]
        cli.call_async(req)
        return True

    def set_release(self, latched: bool):
        """The hardware's e-stop latch: 0xCF to every motor while set."""
        if self.hw_release_latched is latched:
            return
        if self.call_hw("estop", latched):
            self.hw_release_latched = latched
            self.emit("info" if not latched else "warn",
                      "ros2_control: motors released (hardware latch)" if latched
                      else "ros2_control: hardware latch cleared")

    # ============================================================ controllers
    def switch(self, activate: List[str], deactivate: List[str], why: str = ""):
        if not self.cli_switch.service_is_ready():
            return False
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = True
        fut = self.cli_switch.call_async(req)

        def done(f):
            r = f.result()
            ok = r is not None and r.ok
            self.emit("info" if ok else "error",
                      f"switch controllers {'+' + ','.join(activate) if activate else ''}"
                      f"{' -' + ','.join(deactivate) if deactivate else ''}"
                      f"{' (' + why + ')' if why else ''}: {'ok' if ok else 'FAILED'}")
            if not ok:
                self._switch_fail_t = time.monotonic()
        fut.add_done_callback(done)
        return True

    def set_controller(self, name: str, activate: bool):
        others = {DRIVE_CONTROLLER: [STEER_CONTROLLER, WHEEL_CONTROLLER],
                  STEER_CONTROLLER: [DRIVE_CONTROLLER], WHEEL_CONTROLLER: [DRIVE_CONTROLLER]}
        if activate:
            return self.switch([name], others.get(name, []), "manual")
        return self.switch([], [name], "manual")

    def _ensure_owner(self, want: str):
        """Activate the controllers the wanted owner needs, once."""
        with self.lock:
            self.owner_wanted = want
            have = self.owner
            names = {c["name"] for c in self.controllers}
        if not self.cm_up or want == have:
            self._switch_pending_since = 0.0
            return
        now = time.monotonic()
        if self._switch_pending_since and now - self._switch_pending_since < 2.0:
            return                                   # one request in flight
        if now - self._switch_fail_t < 3.0:
            return
        if want == "ros":
            if DRIVE_CONTROLLER not in names:
                return
            self.switch([DRIVE_CONTROLLER], [STEER_CONTROLLER, WHEEL_CONTROLLER], "drive owner ros")
        else:
            if STEER_CONTROLLER not in names or WHEEL_CONTROLLER not in names:
                return
            self._seed_steer_from_state()
            self.switch([STEER_CONTROLLER, WHEEL_CONTROLLER], [DRIVE_CONTROLLER], "drive owner gui")
        self._switch_pending_since = now

    def _seed_steer_from_state(self):
        """Start the joint path from where the wheels are, not from zero."""
        with self.lock:
            seeded = 0
            for i, w in enumerate(WHEELS):
                j = self.joints.get(f"{URDF_WHEEL[w]}_mount_joint")
                if j and j.get("pos") is not None:
                    self.steer_cmd[i] = j["pos"]
                    seeded += 1
            # Only publish steering once every wheel has a real starting point;
            # until then the GUI's own frames (resynced to measured) fill it in.
            self.steer_cmd_valid = seeded == len(WHEELS)
            self.wheel_cmd = [0.0] * 4

    def set_owner(self, owner: Optional[str]):
        self.owner_override = owner if owner in ("ros", "gui") else None
        self.emit("info", f"drive owner: {self.owner_override or 'follow the mode'}")

    # ============================================================ control tick
    def on_control_tick(self, ctl):
        """Called by the Controller's control loop, every tick."""
        now = time.monotonic()
        # Hardware release follows the GUI's arm state. It used to be lifted by
        # the first motion frame to ANY motor, even with the GUI disabled - so
        # the hold command a reconnect sends after Set Home re-armed the motors
        # behind the GUI's back, and swerve_drive_controller drove them.
        armed = bool(ctl.enabled and not ctl.estop)
        if armed != self.gui_armed:
            if not armed:
                self._nav_cancel_t = 0.0
                self.cancel_nav_goals("the rover was disabled / E-STOPped")
            self.gui_armed = armed
            hook = getattr(self, "release_hook", None)
            if hook is not None:
                hook()
        if not armed and self.hw_node and self.hw_release_latched is not True:
            self.set_release(True)
        mode = ctl.command.mode
        want = self.owner_override or ("gui" if mode in GUI_OWNED_MODES else "ros")
        self._ensure_owner(want)

        # twist_mux lock mirrors the GUI's E-STOP (re-sent at 1 Hz: timeout 0.0
        # in twist_mux means the last value holds, but late joiners need one).
        if ctl.estop != self._estop_state or now - self._estop_pub_t > 1.0:
            self.pub_estop.publish(Bool(data=bool(ctl.estop)))
            self._estop_state = ctl.estop
            self._estop_pub_t = now

        # Exploration only runs while the GUI would let the rover move.
        if self.exploring() and not self._explore_stopping and (ctl.estop or not ctl.enabled):
            threading.Thread(target=self.stop_exploration,
                             args=("E-STOP" if ctl.estop else "GUI disabled",),
                             daemon=True).start()

        with self.lock:
            owner = self.owner
        if owner == "ros":
            self._tick_ros(ctl, mode, now)
        elif owner == "gui":
            self._tick_gui(ctl, now)

    def _set_ros_mode(self, ros_mode: str, now: float):
        if now - self._mode_sent_t > 0.2 or ros_mode != self._last_mode_sent:
            self.pub_mode.publish(String(data=ros_mode))
            self._last_mode_sent = ros_mode
            self._mode_sent_t = now

    def _tick_ros(self, ctl, mode: str, now: float):
        ros_mode = ROS_OWNED_MODES.get(mode)
        if now - self._twist_t < 0.04:              # 25 Hz is plenty
            return
        self._twist_t = now
        active = (ros_mode is not None and ctl.enabled and not ctl.estop
                  and not ctl.watchdog_tripped and not ctl._command_is_idle())
        if active:
            self._idle_since = None
            if self.current_mode != ros_mode:
                # ackermann / crab put ANGLES in the Twist fields: never send
                # one until the controller has confirmed it is in that mode.
                self._set_ros_mode(ros_mode, now)
                return
            self._publish_twist(self._twist_for(ctl, mode))
            self._zeros_left = 3
            return
        if self._zeros_left > 0:
            # Released: a few zeros, then silence, so twist_mux hands the
            # wheels to the next source (Nav2, /cmd_vel) after its timeout.
            self._publish_twist([0.0, 0.0, 0.0])
            self._zeros_left -= 1
            return
        # Idle: hand the controller back in SWERVE mode after 0.25 s, before
        # twist_mux's 0.5 s timeout gives the wheels to Nav2 / /cmd_vel /
        # the explorer, whose Twists are plain velocities.
        if self._idle_since is None:
            self._idle_since = now
        if now - self._idle_since > 0.25 and self.current_mode not in ("", "swerve"):
            self._set_ros_mode("swerve", now)

    @staticmethod
    def _twist_for(ctl, mode: str) -> List[float]:
        s, c = ctl.smoothed, ctl.command
        if mode == "swerve":                        # arcs only, see drive_twist
            return list(ctl.drive_twist())
        if mode == "spin":
            return [0.0, 0.0, s["omega"]]
        if mode == "crab":                          # linear.y carries the heading
            return [s["speed"], math.radians(c.heading_deg), 0.0]
        if mode == "ackermann":                     # angular.z = steer, linear.y = rear ratio
            k = c.rear_ratio if c.rear_ratio >= 0 else ctl.cfg.geometry.ackermann_rear_ratio
            return [s["speed"], -abs(k), math.radians(c.steer_deg)]
        return [0.0, 0.0, 0.0]

    def _publish_twist(self, v: List[float]):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = (float(x) for x in v)
        self.pub_web.publish(t)
        self._last_twist = list(v)

    def _tick_gui(self, ctl, now: float):
        with self.lock:
            steer = list(self.steer_cmd)
            wheel = list(self.wheel_cmd) if (ctl.enabled and not ctl.estop) else [0.0] * 4
        if self.steer_cmd_valid:
            self.pub_steer.publish(Float64MultiArray(data=steer))
        self.pub_wheel.publish(Float64MultiArray(data=wheel))

    # ============================================================== exploration
    def exploring(self) -> bool:
        return self.explore_proc is not None and self.explore_proc.poll() is None

    def nav2_ready(self, refresh: bool = False) -> bool:
        """navigate_to_pose is being served. Cached by the 1 Hz poll: a graph
        query is too expensive for the 20 Hz snapshot."""
        if refresh:
            self._nav2 = any(n == "/navigate_to_pose/_action/send_goal"
                             for n, _ in self.get_service_names_and_types())
        return getattr(self, "_nav2", False)

    def start_exploration(self, ctl) -> dict:
        """Launch rover_exploration's frontier explorer (Nav2 goals)."""
        if self.exploring():
            return {"ok": True, "msg": "already exploring"}
        why = None
        if not self.cm_up:
            why = "ros2_control is not running"
        elif not self.nav2_ready(refresh=True):
            why = ("Nav2 is not running (no navigate_to_pose) -- start the full "
                   "stack: ros2 launch rover_bringup real_bringup.launch.py")
        elif ctl.estop:
            why = "E-STOP is latched"
        elif not ctl.enabled:
            why = "the rover is disabled -- press Enable first"
        if why:
            self.emit("warn", f"explore refused: {why}")
            return {"ok": False, "msg": why}
        # Nav2 speaks plain velocities: drive through swerve_drive_controller
        # in swerve mode, and let go of the wheels so the mux falls to Nav2.
        if ctl.command.mode != "swerve":
            ctl.set_mode("swerve")
        self.set_owner(None)
        os.makedirs(os.path.dirname(self.explore_log), exist_ok=True)
        log = open(self.explore_log, "w", encoding="utf-8")
        cmd = ["ros2", "launch", "rover_exploration", "exploration.launch.py"]
        self.explore_proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                             start_new_session=True)
        self.explore_exit = None
        with self.lock:
            self.explore_status = {"state": "starting", "reason": "launching"}
        self.emit("info", "frontier exploration STARTED -- Nav2 is driving "
                          "(any GUI / RC / joystick input overrides it)")
        return {"ok": True, "msg": "exploring"}

    def stop_exploration(self, why: str = "operator") -> dict:
        if self._explore_stopping:
            return {"ok": True, "msg": "stopping"}
        self._explore_stopping = True
        try:
            if self.exploring():
                try:
                    # The explorer cancels its own goal on SIGINT, then exits.
                    os.killpg(self.explore_proc.pid, signal.SIGINT)
                    self.explore_proc.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(self.explore_proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            # Belt and braces: cancel every navigate_to_pose goal, whoever sent it.
            if self.cli_nav_cancel.service_is_ready():
                self.cli_nav_cancel.call_async(CancelGoal.Request())
            self.emit("warn" if why != "operator" else "info",
                      f"frontier exploration STOPPED ({why}) -- Nav2 goals cancelled")
            return {"ok": True, "msg": "stopped"}
        finally:
            self._explore_stopping = False

    def _check_explore(self):
        if self.explore_proc is not None and self.explore_proc.poll() is not None \
                and self.explore_exit is None:
            self.explore_exit = self.explore_proc.returncode

    # ================================================================ drivetrain
    def drivetrain_running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def _check_proc(self):
        if self.proc is not None and self.proc.poll() is not None and self.proc_exit is None:
            self.proc_exit = self.proc.returncode
            self.emit("error", f"drivetrain launch exited (code {self.proc_exit}) -- "
                               f"see {self.proc_log}")

    def start_drivetrain(self, mock: Optional[bool] = None) -> dict:
        if mock is not None:
            self.proc_mock = bool(mock)
        if self.drivetrain_running():
            return {"ok": True, "msg": "already running"}
        # Decide on fresh facts, not on the 1-2 s poll timers: a second
        # controller_manager, or a second master on can0, must never start.
        self._poll_system()
        if self.cm_up or self.cli_list.wait_for_service(timeout_sec=2.0):
            self.attach = True
            self.emit("info", "controller_manager already running -- attaching to it")
            return {"ok": True, "msg": "controller_manager already up (attached)"}
        if not self.proc_mock and self.wheel_control_service == "active":
            msg = ("wheel-control.service is running and owns can0 -- stop it first: "
                   "sudo systemctl stop wheel-control.service")
            self.emit("error", msg)
            return {"ok": False, "msg": msg}
        os.makedirs(os.path.dirname(self.proc_log), exist_ok=True)
        log = open(self.proc_log, "w", encoding="utf-8")
        cmd = ["ros2", "launch", "rover_bringup", "drivetrain.launch.py",
               f"can_interface:={self.can_interface}",
               f"use_mock_hardware:={'true' if self.proc_mock else 'false'}"]
        self.proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        self.proc_exit = None
        self.hw_release_latched = None
        self.emit("info", f"starting drivetrain ({'MOCK' if self.proc_mock else 'real CAN'}): "
                          f"{' '.join(cmd)}")
        return {"ok": True, "msg": "starting"}

    def stop_drivetrain(self) -> dict:
        if not self.drivetrain_running():
            return {"ok": True, "msg": "not started by this GUI" if self.cm_up else "not running"}
        self._publish_twist([0.0, 0.0, 0.0])
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.emit("info", "drivetrain stopped")
        with self.lock:
            self.controllers, self.hardware, self.cm_up = [], [], False
            self.owner = ""
        self.telemetry_sub = None
        self.hw_node = ""
        self.hw_clients = {}
        self.hw_release_latched = None
        return {"ok": True, "msg": "stopped"}

    def log_tail(self, n: int = 25) -> List[str]:
        try:
            with open(self.proc_log, encoding="utf-8", errors="replace") as f:
                return [l.rstrip() for l in f.readlines()[-n:]]
        except OSError:
            return []

    # ================================================================= snapshot
    def snapshot(self) -> dict:
        return _finite(self._snapshot())

    def _snapshot(self) -> dict:
        with self.lock:
            joints = {n: {"pos": d["pos"], "vel": d["vel"], "age": _age(d["t"])}
                      for n, d in self.joints.items()}
            tel = {n: {k: v for k, v in d.items() if k != "t"} | {"age": _age(d.get("t"))}
                   for n, d in self.telemetry.items()}
            active_input = None
            inputs = []
            for topic, prio, who in MUX_INPUTS:
                d = self.mux_inputs[topic]
                live = d["t"] is not None and time.monotonic() - d["t"] < 0.5
                inputs.append({"topic": "/" + topic, "priority": prio, "source": who,
                               "value": d["value"], "age": _age(d["t"]), "hz": d["rate"].hz,
                               "live": live})
                if live and active_input is None:
                    active_input = "/" + topic
            jm = [{"can_id": s.can_id, "joint": s.name, "steer": s.is_steer,
                   "invert": s.invert, "gear": s.gear}
                  for s in sorted(self.joint_map.values(), key=lambda s: s.can_id)]
            return {
                "cm_up": self.cm_up, "attach": self.attach,
                "drivetrain": {"running": self.drivetrain_running(), "mock": self.proc_mock,
                               "exit": self.proc_exit, "log": self.proc_log,
                               "pid": self.proc.pid if self.drivetrain_running() else None},
                "owner": self.owner, "owner_wanted": self.owner_wanted,
                "owner_override": self.owner_override,
                "controllers": self.controllers, "hardware": self.hardware,
                "hw_node": self.hw_node, "telemetry_topic": self.telemetry_topic,
                "hw_release_latched": self.hw_release_latched,
                "joints": joints, "joint_hz": self.joint_rate.hz, "telemetry": tel,
                "joint_map": jm,
                "current_mode": self.current_mode,
                "mux": {"inputs": inputs, "active": active_input,
                        "out": self.mux_out, "out_age": _age(self.mux_out_t),
                        "out_hz": self.mux_rate.hz, "estop_lock": self.estop_lock_seen},
                "gui_twist": self._last_twist,
                "joint_cmd": {"steer": self.steer_cmd, "wheel": self.wheel_cmd},
                "odom": ({k: v for k, v in self.odom.items() if k != "t"} | {"age": _age(self.odom["t"])})
                        if self.odom else None,
                "can_link": self.can_link,
                "wheel_control_service": self.wheel_control_service,
                "explore": {"running": self.exploring(), "status": self.explore_status,
                            "status_age": _age(self.explore_status_t),
                            "exit": self.explore_exit, "log": self.explore_log,
                            "nav2": self.nav2_ready() if self.cm_up else False},
            }

    def shutdown(self):
        if self.exploring():
            self.stop_exploration("GUI shutting down")
        try:
            self._publish_twist([0.0, 0.0, 0.0])
        except Exception:  # noqa: BLE001
            pass
        if not self.attach:
            self.stop_drivetrain()
        try:
            self._executor.shutdown(timeout_sec=1.0)
        except Exception:  # noqa: BLE001
            pass


_bridge: Optional[RosBridge] = None


def get_bridge(emit, attach: bool, mock: bool, can_interface: str) -> RosBridge:
    """One ROS node per process, shared across Connect/Disconnect."""
    global _bridge
    if _bridge is None:
        if not rclpy.ok():
            rclpy.init(args=None)
        _bridge = RosBridge(emit, attach=attach, mock=mock, can_interface=can_interface)
    return _bridge
