#!/usr/bin/env python3
"""Web GUI for the ros2_control swerve drivetrain.

A ROS 2 node that serves a browser UI and bridges it to ros2_control. Unlike a
standalone control server, this holds NO kinematics and NO safety logic of its
own -- every command becomes a ROS message and the controller decides what the
wheels do. Close the browser and the controller's own cmd_vel timeout stops the
rover; the GUI is a client, not the authority.

    ros2 run rover_bringup swerve_web_gui.py
    ros2 run rover_bringup swerve_web_gui.py --ros-args -p port:=8081

Then open http://<robot-ip>:8080.

WHAT IT TALKS TO
----------------
    publishes  /cmd_vel_web                            Twist  (twist_mux, priority 110)
               /swerve_drive_controller/set_mode       String
               /manual_steer_controller/commands       Float64MultiArray
    subscribes /joint_states                           JointState
               /robot_description                      String (joint directions, radius)
               /swerve_drive_controller/odom           Odometry
               /swerve_drive_controller/current_mode   String
    calls      /controller_manager/list_controllers
               /controller_manager/switch_controller

Only stdlib HTTP is used, so there is nothing to pip install on the robot:
rclpy already brings in everything else.

WHY COMMANDS GO THROUGH twist_mux
---------------------------------
The GUI is one command source among several (nav2, keyboard, joystick) and the
mux is what arbitrates them. Publishing straight to the controller would bypass
the priority ladder AND the e_stop lock. It was also a silent failure: the
controller subscribes to Twist, and a TwistStamped publisher on the same topic
is a type clash that DDS resolves by delivering nothing.

MODES AND AUTONOMY
------------------
ackermann and crab reuse Twist fields for ANGLES (see send_cmd). The mode is
controller state, so if the GUI left the controller in ackermann and nav2 took
over, nav2's yaw rate would be read as a steering angle. So the GUI asserts
its mode at the start of every burst of input and hands the controller back
to swerve as soon as the operator goes idle - well inside twist_mux's 0.5 s
input timeout, i.e. before nav2 can regain the mux.

JOINT DIRECTIONS
----------------
Joint values are in URDF coordinates; the steering axes point DOWN (-z) and
the left wheel axles point -y. Displayed angles and speeds, and manual jog
targets, are converted to body terms (CCW-positive, forward-positive) using
the axes read from /robot_description, exactly as the controller does.
"""
import base64
import hashlib
import json
import math
import os
import socket
import struct
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, SwitchController
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterValue as ParamValue
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger

WHEELS = ("FL", "FR", "BL", "BR")
STEER_JOINTS = [f"{w}_mount_joint" for w in WHEELS]
DRIVE_JOINTS = [f"{w}_wheel_joint" for w in WHEELS]
SWERVE_CTRL = "swerve_drive_controller"
MANUAL_CTRL = "manual_steer_controller"
# The hardware component hosts its own node, named after the ros2_control tag.
HW_NODE = "/SteadywinSwerve"

# Every volatile driver parameter, grouped for the configuration panel.
TUNING = [
    ("steer.max_iq_A", "Steer max Iq", "A", 0.1),
    ("steer.pos_max_speed_rpm", "Steer pos speed", "rpm", 1.0),
    ("steer.pos_kp", "Steer pos Kp", "", 0.1),
    ("steer.pos_ki", "Steer pos Ki", "", 0.01),
    ("steer.spd_kp", "Steer spd Kp", "", 0.01),
    ("steer.spd_ki", "Steer spd Ki", "", 0.001),
    ("drive.max_iq_A", "Drive max Iq", "A", 0.1),
    ("drive.max_speed_rpm", "Drive max speed", "rpm", 1.0),
    ("drive.accel_rpm_s", "Drive accel", "rpm/s", 10.0),
    ("drive.spd_kp", "Drive spd Kp", "", 0.01),
    ("drive.spd_ki", "Drive spd Ki", "", 0.001),
]



def json_safe(obj):
    """NaN/inf -> None, recursively.

    json.dumps writes float('nan') as a bare NaN, which is not JSON: the
    browser's JSON.parse rejects the WHOLE message, so one NaN field (Gazebo
    reports joint effort as NaN) left the GUI showing no live data at all.
    """
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: json_safe(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [json_safe(v) for v in obj]
    return obj

class SwerveWebGui(Node):
    def __init__(self):
        super().__init__("swerve_web_gui")
        self.declare_parameter("port", 8080)
        self.declare_parameter("controller", SWERVE_CTRL)
        self.declare_parameter("cmd_topic", "/cmd_vel_web")
        # The mode autonomy expects the controller to be in when nobody is
        # driving from here. Must match swerve_drive_controller's default_mode.
        self.declare_parameter("autonomy_mode", "swerve")
        # Silence after which the operator counts as idle. Well under
        # twist_mux's 0.5 s timeout, so the controller is back in the autonomy
        # mode before nav2 can win the mux.
        self.declare_parameter("idle_after_s", 0.25)
        self.port = int(self.get_parameter("port").value)
        ctrl = self.get_parameter("controller").value
        self.autonomy_mode = str(self.get_parameter("autonomy_mode").value)
        self.idle_after_s = float(self.get_parameter("idle_after_s").value)

        self.cmd_pub = self.create_publisher(Twist, self.get_parameter("cmd_topic").value, 10)
        self.mode_pub = self.create_publisher(String, f"/{ctrl}/set_mode", 1)
        self.manual_pub = self.create_publisher(
            Float64MultiArray, f"/{MANUAL_CTRL}/commands", 10)

        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        # Latched by robot_state_publisher.
        self.create_subscription(
            String, "/robot_description", self._on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        # URDF joint directions; identity until the description arrives.
        self.steer_sign = {w: 1.0 for w in WHEELS}
        self.drive_sign = {w: 1.0 for w in WHEELS}
        self.wheel_radius = 0.0
        # Mode handshake with the controller, see MODES AND AUTONOMY above.
        self.asserted_mode = None
        self.last_cmd_time = 0.0
        self.create_subscription(Odometry, f"/{ctrl}/odom", self._on_odom, 10)
        self.create_subscription(
            String, f"/{ctrl}/current_mode", self._on_mode,
            rclpy.qos.QoSProfile(
                depth=1,
                durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=rclpy.qos.ReliabilityPolicy.RELIABLE))

        self.create_subscription(
            DiagnosticArray, f"{HW_NODE}/telemetry", self._on_telem, 5)

        self.list_cli = self.create_client(
            ListControllers, "/controller_manager/list_controllers")
        self.switch_cli = self.create_client(
            SwitchController, "/controller_manager/switch_controller")
        # Hardware verbs. These live on the hardware component's own node
        # because they have no natural home in a command interface.
        self.hw_srv = {
            n: self.create_client(Trigger, f"{HW_NODE}/{n}")
            for n in ("zero_here", "capture_zero", "go_home",
                      "clear_faults", "push_params")
        }
        self.estop_cli = self.create_client(SetBool, f"{HW_NODE}/estop")
        self.get_param_cli = self.create_client(
            GetParameters, f"{HW_NODE}/get_parameters")
        self.set_param_cli = self.create_client(
            SetParameters, f"{HW_NODE}/set_parameters")

        self.state = {
            "mode": "swerve",
            "joints": {},
            "odom": {"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0},
            "controllers": [],
            "active": "",
            "motors": [],
            "estop": False,
            "params": {},
            "can": {},
            "log": [],
        }
        self.lock = threading.Lock()
        self.logbuf = deque(maxlen=300)
        self.create_timer(1.0, self._poll_controllers)
        self.create_timer(2.0, self._poll_params)
        self.create_timer(3.0, self._poll_can)
        self.create_timer(0.05, self._yield_when_idle)
        self.get_logger().info(f"web GUI on http://0.0.0.0:{self.port}")

    # ------------------------------------------------------------ inputs --
    def _on_joints(self, msg: JointState):
        with self.lock:
            for i, name in enumerate(msg.name):
                e = self.state["joints"].setdefault(name, {})
                if i < len(msg.position):
                    e["position"] = msg.position[i]
                if i < len(msg.velocity):
                    e["velocity"] = msg.velocity[i]

    def _on_description(self, msg: String):
        """Read steering/drive axis directions and the wheel radius.

        Every joint in the chain is taken at zero, as the controller does.
        """
        try:
            root = ET.fromstring(msg.data)
        except ET.ParseError as e:
            self.log(f"robot_description does not parse: {e}", "warn")
            return
        joints = {j.get("name"): j for j in root.findall("joint")}
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}

        def rot(rpy):
            r, p, y = rpy
            cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                                      math.sin(p), math.cos(y), math.sin(y))
            return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                    [-sp, cp * sr, cp * cr]]

        def mul(a, b):
            return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
                    for i in range(3)]

        def orientation(link):
            """Rotation of `link` in the tree root, joints at zero."""
            R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
            while link in by_child:
                j = by_child[link]
                o = j.find("origin")
                rpy = [float(v) for v in ((o.get("rpy") if o is not None else None)
                                          or "0 0 0").split()]
                R = mul(rot(rpy), R)
                link = j.find("parent").get("link")
            return R

        def axis_in_root(joint):
            a = [float(v) for v in (joint.find("axis").get("xyz")).split()]
            R = orientation(joint.find("child").get("link"))
            return [sum(R[i][k] * a[k] for k in range(3)) for i in range(3)]

        try:
            steer, drive = {}, {}
            for w, sj, dj in zip(WHEELS, STEER_JOINTS, DRIVE_JOINTS):
                steer[w] = 1.0 if axis_in_root(joints[sj])[2] > 0 else -1.0
                drive[w] = 1.0 if axis_in_root(joints[dj])[1] > 0 else -1.0
            radius = 0.0
            for link in root.findall("link"):
                if link.get("name") == DRIVE_JOINTS[0].replace("_joint", "_link"):
                    cyl = link.find("collision/geometry/cylinder")
                    if cyl is not None:
                        radius = float(cyl.get("radius"))
        except (KeyError, AttributeError, ValueError) as e:
            self.log(f"robot_description: cannot read drivetrain joints ({e})", "warn")
            return
        with self.lock:
            self.steer_sign, self.drive_sign, self.wheel_radius = steer, drive, radius
        self.log("joint directions from URDF: steer " +
                 " ".join(f"{w}{'+' if steer[w] > 0 else '-'}" for w in WHEELS) +
                 ", drive " + " ".join(f"{w}{'+' if drive[w] > 0 else '-'}" for w in WHEELS) +
                 f", wheel radius {radius:.4f} m")

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        with self.lock:
            self.state["odom"] = {
                "x": msg.pose.pose.position.x,
                "y": msg.pose.pose.position.y,
                "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y),
                                  1 - 2 * (q.y * q.y + q.z * q.z)),
                "vx": msg.twist.twist.linear.x,
                "vy": msg.twist.twist.linear.y,
                "wz": msg.twist.twist.angular.z,
            }

    def _on_mode(self, msg: String):
        with self.lock:
            self.state["mode"] = msg.data
        self.log(f"mode -> {msg.data}")

    def _on_telem(self, msg: DiagnosticArray):
        motors = []
        for st in msg.status:
            kv = {p.key: p.value for p in st.values}
            def f(k, d=0.0):
                try:
                    return float(kv.get(k, d))
                except ValueError:
                    return d
            motors.append({
                "joint": st.name,
                "can_id": int(f("can_id")),
                "is_steering": f("is_steering") > 0.5,
                "position_rad": f("position_rad"),
                "velocity_rads": f("velocity_rads"),
                "command": f("command"),
                "current_A": f("current_A"),
                "voltage_V": f("voltage_V"),
                "temperature_C": f("temperature_C"),
                "fault_code": int(f("fault_code")),
                "online": f("online") > 0.5,
                "level": int(st.level),
                "message": st.message,
            })
        with self.lock:
            self.state["motors"] = motors

    def log(self, msg, level="info"):
        self.logbuf.append({"t": time.time(), "level": level, "msg": msg})
        self.get_logger().info(msg) if level == "info" else self.get_logger().warn(msg)

    def _poll_params(self):
        if not self.get_param_cli.service_is_ready():
            return
        req = GetParameters.Request()
        req.names = [k for k, _, _, _ in TUNING]
        fut = self.get_param_cli.call_async(req)

        def done(f):
            try:
                res = f.result()
            except Exception:
                return
            out = {}
            for name, v in zip(req.names, res.values):
                if v.type == ParamValue.PARAMETER_DOUBLE:
                    out[name] = v.double_value
            with self.lock:
                self.state["params"] = out
        fut.add_done_callback(done)

    def _poll_can(self):
        """Read the CAN interface state straight from the kernel.

        `ip -details link show` is the authority: the hardware component only
        knows whether its socket opened, not whether the link is UP, what
        bitrate it negotiated, or whether it has gone bus-off.
        """
        info = {"name": "", "state": "unknown", "bitrate": 0, "present": False}
        try:
            name = os.environ.get("ROVER_CAN_IF", "can0")
            info["name"] = name
            out = subprocess.run(
                ["ip", "-details", "-json", "link", "show", name],
                capture_output=True, text=True, timeout=2)
            if out.returncode == 0 and out.stdout.strip():
                d = json.loads(out.stdout)[0]
                info["present"] = True
                info["state"] = d.get("operstate", "?")
                info["flags"] = d.get("flags", [])
                li = d.get("linkinfo", {}).get("info_data", {})
                info["bitrate"] = li.get("bittiming", {}).get("bitrate", 0)
                info["can_state"] = li.get("state", "")
        except Exception:
            pass
        with self.lock:
            self.state["can"] = info

    def _poll_controllers(self):
        if not self.list_cli.service_is_ready():
            return
        fut = self.list_cli.call_async(ListControllers.Request())
        fut.add_done_callback(self._got_controllers)

    def _got_controllers(self, fut):
        try:
            res = fut.result()
        except Exception:
            return
        with self.lock:
            self.state["controllers"] = [
                {"name": c.name, "state": c.state, "type": c.type} for c in res.controller]
            active = [c.name for c in res.controller
                      if c.state == "active" and c.name in (SWERVE_CTRL, MANUAL_CTRL)]
            self.state["active"] = active[0] if active else ""

    # ----------------------------------------------------------- outputs --
    def send_cmd(self, body: dict):
        """Map a GUI command onto a Twist for the active mode.

        The mode-specific meanings are the controller's contract, restated here
        because they are not a Twist's usual interpretation:
          swerve     linear.x/y = body velocity, angular.z = yaw rate
          spot       angular.z  = yaw rate
          crab       linear.x   = speed, linear.y = heading in radians
          ackermann  linear.x   = speed, angular.z = steer angle,
                     linear.y   = rear counter-steer ratio
        """
        m = Twist()
        mode = body.get("mode", self.state["mode"])
        if mode == "swerve":
            m.linear.x = float(body.get("vx", 0.0))
            m.linear.y = float(body.get("vy", 0.0))
            m.angular.z = float(body.get("omega", 0.0))
        elif mode == "spot":
            m.angular.z = float(body.get("omega", 0.0))
        elif mode == "crab":
            m.linear.x = float(body.get("speed", 0.0))
            m.linear.y = math.radians(float(body.get("heading_deg", 0.0)))
        elif mode == "ackermann":
            m.linear.x = float(body.get("speed", 0.0))
            m.angular.z = math.radians(float(body.get("steer_deg", 0.0)))
            m.linear.y = float(body.get("rear_ratio", 0.0))
        else:
            return
        # Assert the mode BEFORE the first command of a burst. set_mode is
        # reliable and one hop; the command goes through twist_mux, so the
        # mode lands first in practice.
        if mode != self.asserted_mode:
            self.mode_pub.publish(String(data=mode))
            self.asserted_mode = mode
        self.last_cmd_time = time.monotonic()
        self.cmd_pub.publish(m)

    def _yield_when_idle(self):
        """Hand the controller back to the autonomy mode once input stops."""
        if self.asserted_mode in (None, self.autonomy_mode):
            return
        if time.monotonic() - self.last_cmd_time < self.idle_after_s:
            return
        self.mode_pub.publish(String(data=self.autonomy_mode))
        self.asserted_mode = self.autonomy_mode

    def set_mode(self, mode: str):
        """The operator picked a mode tab.

        Deliberately NOT forwarded to the controller here: selecting a tab is
        not driving, and switching the controller while nav2 holds the mux
        would reinterpret nav2's commands. send_cmd asserts it when the
        operator actually drives.
        """
        self.log(f"GUI mode selected: {mode}")

    def send_manual(self, angles_deg: dict):
        """Jog targets arrive in BODY degrees (CCW-positive)."""
        with self.lock:
            sign = dict(self.steer_sign)
        msg = Float64MultiArray()
        msg.data = [sign[w] * math.radians(float(angles_deg.get(w, 0.0))) for w in WHEELS]
        self.manual_pub.publish(msg)

    def switch(self, activate: str, deactivate: str):
        if not self.switch_cli.service_is_ready():
            return False, "controller_manager not available"
        req = SwitchController.Request()
        req.activate_controllers = [activate] if activate else []
        req.deactivate_controllers = [deactivate] if deactivate else []
        # STRICT: if the swap cannot be done atomically, do nothing. A partial
        # switch would leave the drivetrain with no controller claiming it.
        req.strictness = SwitchController.Request.STRICT
        self.switch_cli.call_async(req)
        return True, f"switching to {activate}"

    # ------------------------------------------------------------ verbs --
    def call_hw(self, name: str):
        cli = self.hw_srv.get(name)
        if cli is None or not cli.service_is_ready():
            self.log(f"{name}: hardware service not available "
                     f"(is the real hardware plugin loaded?)", "warn")
            return False, "hardware service not available"
        cli.call_async(Trigger.Request())
        self.log(f"hardware: {name}")
        return True, name

    def set_estop(self, on: bool):
        if not self.estop_cli.service_is_ready():
            self.log("e-stop: hardware service not available", "warn")
            return False, "hardware service not available"
        req = SetBool.Request()
        req.data = bool(on)
        self.estop_cli.call_async(req)
        with self.lock:
            self.state["estop"] = bool(on)
        self.log("E-STOP LATCHED" if on else "e-stop cleared", "warn")
        return True, "ok"

    def set_params(self, values: dict):
        """Push tuning values to the hardware node, then have it write them
        over CAN. Setting the parameter alone only updates this process's copy;
        push_params is what reaches the motors."""
        if not self.set_param_cli.service_is_ready():
            return False, "hardware parameter service not available"
        req = SetParameters.Request()
        for k, v in values.items():
            if k not in [n for n, _, _, _ in TUNING]:
                continue
            p = ParamMsg()
            p.name = k
            p.value.type = ParamValue.PARAMETER_DOUBLE
            p.value.double_value = float(v)
            req.parameters.append(p)
        if not req.parameters:
            return False, "nothing recognised to set"
        self.set_param_cli.call_async(req)
        self.log(f"tuning set: {', '.join(values)}")
        return True, "set"

    def arm(self, on: bool):
        """Arm = the drive controller is active and owns the joints.
        Disarm = deactivate it, which makes the hardware release the motors
        (0xCF) in on_deactivate. Distinct from E-STOP, which latches in the
        hardware and keeps asserting the release regardless of controllers."""
        if not self.switch_cli.service_is_ready():
            return False, "controller_manager not available"
        req = SwitchController.Request()
        if on:
            req.activate_controllers = [SWERVE_CTRL]
        else:
            req.deactivate_controllers = [SWERVE_CTRL, MANUAL_CTRL]
        req.strictness = SwitchController.Request.BEST_EFFORT
        self.switch_cli.call_async(req)
        self.log("ARMED" if on else "DISARMED - motors released")
        return True, "ok"

    def restart_controller(self):
        """Deactivate then reactivate, which re-seeds the controller's targets
        from the measured wheel positions."""
        if not self.switch_cli.service_is_ready():
            return False, "controller_manager not available"
        off = SwitchController.Request()
        off.deactivate_controllers = [SWERVE_CTRL]
        off.strictness = SwitchController.Request.BEST_EFFORT
        self.switch_cli.call_async(off)

        def later():
            on = SwitchController.Request()
            on.activate_controllers = [SWERVE_CTRL]
            on.strictness = SwitchController.Request.BEST_EFFORT
            self.switch_cli.call_async(on)
            self.log("controller restarted")
        threading.Timer(1.0, later).start()
        return True, "restarting"

    def can_link(self, up: bool):
        """Raise or drop the CAN interface.

        Needs CAP_NET_ADMIN. Rather than run the whole GUI as root, grant just
        the one binary:  sudo setcap cap_net_admin+ep $(which ip)
        """
        name = self.state.get("can", {}).get("name") or os.environ.get("ROVER_CAN_IF", "can0")
        try:
            if up:
                subprocess.run(["ip", "link", "set", name, "down"],
                               capture_output=True, timeout=3)
                subprocess.run(["ip", "link", "set", name, "type", "can",
                                "bitrate", "1000000"], capture_output=True, timeout=3)
                r = subprocess.run(["ip", "link", "set", name, "up"],
                                   capture_output=True, text=True, timeout=3)
            else:
                r = subprocess.run(["ip", "link", "set", name, "down"],
                                   capture_output=True, text=True, timeout=3)
        except Exception as e:
            self.log(f"CAN {name}: {e}", "warn")
            return False, str(e)
        if r.returncode != 0:
            msg = (r.stderr or "").strip() or "failed"
            self.log(f"CAN {name} {'up' if up else 'down'}: {msg}", "warn")
            return False, msg
        self.log(f"CAN {name} {'up' if up else 'down'}")
        return True, "ok"

    def snapshot(self) -> dict:
        with self.lock:
            s = json.loads(json.dumps(self.state))
            steer, drive, radius = dict(self.steer_sign), dict(self.drive_sign), self.wheel_radius
        wheels = []
        for i, w in enumerate(WHEELS):
            sj = s["joints"].get(STEER_JOINTS[i], {})
            dj = s["joints"].get(DRIVE_JOINTS[i], {})
            # Body terms: CCW-positive angle, forward-positive wheel speed.
            rads = drive[w] * dj.get("velocity", 0.0)
            wheels.append({
                "wheel": w,
                "angle_deg": steer[w] * math.degrees(sj.get("position", 0.0)),
                "wheel_rads": rads,
                "speed_ms": rads * radius,
            })
        s["wheels"] = wheels
        s["wheel_radius"] = radius
        s["log"] = list(self.logbuf)[-40:]
        return s


# ============================================================================
#  MINIMAL WEBSOCKET (RFC 6455)
# ============================================================================
# Implemented against the stdlib rather than pulling in a dependency, because
# this runs on a robot and `pip install` on a flight computer is a liability.
#
# WHY WEBSOCKET AT ALL: an HTTP POST per command pays a request/response round
# trip and, without keep-alive, a TCP handshake as well. At a 50 Hz command
# rate that is the dominant source of latency between a keypress and the
# wheels. A persistent frame-based socket removes both.

_WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def ws_accept_key(client_key: str) -> str:
    digest = hashlib.sha1((client_key + _WS_MAGIC).encode()).digest()
    return base64.b64encode(digest).decode()


def ws_send(sock, payload: bytes, opcode: int = 0x1) -> None:
    """Server-to-client frames are never masked."""
    header = bytearray([0x80 | opcode])
    n = len(payload)
    if n < 126:
        header.append(n)
    elif n < (1 << 16):
        header.append(126)
        header += struct.pack("!H", n)
    else:
        header.append(127)
        header += struct.pack("!Q", n)
    sock.sendall(bytes(header) + payload)


def ws_recv(sock):
    """Returns (opcode, payload) or None when the peer goes away."""
    def need(n):
        buf = b""
        while len(buf) < n:
            chunk = sock.recv(n - len(buf))
            if not chunk:
                return None
            buf += chunk
        return buf

    head = need(2)
    if head is None:
        return None
    opcode = head[0] & 0x0F
    masked = head[1] & 0x80
    length = head[1] & 0x7F
    if length == 126:
        ext = need(2)
        if ext is None:
            return None
        length = struct.unpack("!H", ext)[0]
    elif length == 127:
        ext = need(8)
        if ext is None:
            return None
        length = struct.unpack("!Q", ext)[0]
    mask = need(4) if masked else None
    if masked and mask is None:
        return None
    payload = need(length) if length else b""
    if payload is None:
        return None
    if masked:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    return opcode, payload


# ============================================================================
#  HTTP
# ============================================================================
class Handler(BaseHTTPRequestHandler):
    node: SwerveWebGui = None
    webdir: str = ""
    # HTTP/1.1 so connections are reused; without it every fetch() pays a fresh
    # TCP handshake.
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        # Nagle batches small writes for up to ~40 ms waiting for more data.
        # Every message here is small and latency-critical, which is exactly
        # the case Nagle hurts.
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def log_message(self, *_args):
        pass                                   # keep the ROS log readable

    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _file(self, name, ctype):
        path = os.path.join(self.webdir, name)
        if not os.path.isfile(path):
            self._send(404, b"not found", "text/plain")
            return
        with open(path, "rb") as f:
            self._send(200, f.read(), ctype)

    def _serve_ws(self):
        key = self.headers.get("Sec-WebSocket-Key")
        if not key:
            self._send(400, b"missing key", "text/plain")
            return
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", ws_accept_key(key))
        self.end_headers()
        sock = self.connection
        node = self.node

        # One thread pushes state at 20 Hz; this thread handles inbound
        # commands the instant they arrive, so an input is never waiting on a
        # polling tick.
        stop = threading.Event()

        def pump():
            while not stop.is_set():
                try:
                    ws_send(sock, json.dumps(json_safe(node.snapshot())).encode())
                except OSError:
                    return
                stop.wait(0.05)

        t = threading.Thread(target=pump, daemon=True)
        t.start()
        try:
            while True:
                frame = ws_recv(sock)
                if frame is None:
                    break
                opcode, payload = frame
                if opcode == 0x8:                     # close
                    break
                if opcode == 0x9:                     # ping
                    ws_send(sock, payload, opcode=0xA)
                    continue
                if opcode != 0x1:
                    continue
                try:
                    body = json.loads(payload)
                except json.JSONDecodeError:
                    continue
                kind = body.get("t", "cmd")
                if kind == "cmd":
                    node.send_cmd(body)
                elif kind == "mode":
                    node.set_mode(str(body.get("mode", "swerve")))
                elif kind == "manual":
                    node.send_manual(body.get("angles", {}))
        except OSError:
            pass
        finally:
            stop.set()

    def do_GET(self):
        if self.path == "/ws":
            self._serve_ws()
            return
        if self.path in ("/", "/index.html"):
            self._file("index.html", "text/html")
        elif self.path == "/app.js":
            self._file("app.js", "application/javascript")
        elif self.path == "/style.css":
            self._file("style.css", "text/css")
        elif self.path == "/api/state":
            self._send(200, json.dumps(json_safe(self.node.snapshot())))
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0))
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except json.JSONDecodeError:
            self._send(400, json.dumps({"error": "bad json"}))
            return

        if self.path == "/api/cmd":
            self.node.send_cmd(body)
            self._send(200, json.dumps({"ok": True}))
        elif self.path == "/api/mode":
            self.node.set_mode(str(body.get("mode", "swerve")))
            self._send(200, json.dumps({"ok": True}))
        elif self.path == "/api/manual":
            self.node.send_manual(body.get("angles", {}))
            self._send(200, json.dumps({"ok": True}))
        elif self.path == "/api/hw":
            ok, msg = self.node.call_hw(str(body.get("action", "")))
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": msg}))
        elif self.path == "/api/estop":
            ok, msg = self.node.set_estop(bool(body.get("on", True)))
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": msg}))
        elif self.path == "/api/arm":
            ok, msg = self.node.arm(bool(body.get("on", True)))
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": msg}))
        elif self.path == "/api/restart":
            ok, msg = self.node.restart_controller()
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": msg}))
        elif self.path == "/api/params":
            ok, msg = self.node.set_params(body.get("values", {}))
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": msg}))
        elif self.path == "/api/can":
            ok, msg = self.node.can_link(bool(body.get("up", True)))
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": msg}))
        elif self.path == "/api/switch":
            to = str(body.get("to", ""))
            if to == "manual":
                ok, msg = self.node.switch(MANUAL_CTRL, SWERVE_CTRL)
            elif to == "swerve":
                ok, msg = self.node.switch(SWERVE_CTRL, MANUAL_CTRL)
            else:
                ok, msg = False, "to must be 'swerve' or 'manual'"
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": msg}))
        else:
            self._send(404, json.dumps({"error": "no such endpoint"}))


def main():
    rclpy.init()
    node = SwerveWebGui()
    Handler.node = node
    try:
        Handler.webdir = os.path.join(
            get_package_share_directory("rover_bringup"), "web")
    except Exception:
        Handler.webdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "web")

    server = ThreadingHTTPServer(("0.0.0.0", node.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
