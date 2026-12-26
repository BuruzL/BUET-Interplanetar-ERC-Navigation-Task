#!/usr/bin/env python3
"""Web GUI for the SIMULATED rover.

    ros2 run rover_bringup sim_web_gui.py
    ros2 run rover_bringup sim_web_gui.py --ros-args -p port:=8081

Then open http://localhost:8080.

HOW THIS DIFFERS FROM swerve_web_gui.py
---------------------------------------
The real rover runs `swerve_drive_controller`, which owns the mode kinematics
and switches modes over a topic. The simulator runs the older Python
`controller.py`, which does plain swerve IK from a Twist and knows nothing
about modes. Rather than change a working autonomy stack, this GUI does the
mode maths itself and emits an ordinary Twist.

That works because EVERY mode is expressible as a body twist:

    swerve     (vx, vy, wz) straight through
    spot       (0, 0, wz)
    crab       (v*cos(theta), v*sin(theta), 0)
    ackermann  the ICR must lie on the REAR AXLE for the rear wheels to stay
               straight. A wheel at (px, py) moves at (vx - wz*py, vy + wz*px),
               so at a rear wheel the lateral term is vy + wz*x_rear. Setting
               that to zero gives vy = -wz*x_rear, with wz = v*tan(d)/L.
               On a body whose axles are symmetric that reduces to wz*L/2 -
               but this rover's are NOT (front +0.37305, rear -0.52017), so the
               general form is required. Using L/2 here leaves the rear wheels
               steering by several degrees.

Verified numerically against the swerve IK using the ACTUAL geometry: rear
wheels come out at 0.00 deg and cot(inner) - cot(outer) = track/wheelbase
(0.788328 with the measured geometry) to six decimals at 10, 25 and
40 degrees of steer.

There is deliberately NO CAN, no Steadywin parameters, no Iq/Kp/Ki tuning and
no flash-writing zero capture here - none of that exists in simulation, and a
control that does nothing is worse than one that is absent.
"""
import base64
import hashlib
import json
import math
import os
import socket
import struct
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

WHEELS = ("FL", "FR", "BL", "BR")
STEER_JOINTS = [f"{w}_mount_joint" for w in WHEELS]
DRIVE_JOINTS = [f"{w}_wheel_joint" for w in WHEELS]
# The base controller (the same one the real rover runs) and the per-wheel jog
# controller the GUI switches to for manual steering.
BASE_CTRL = "swerve_drive_controller"
MANUAL_CTRL = "manual_steer_controller"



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

class SimWebGui(Node):
    def __init__(s):
        super().__init__("sim_web_gui")
        s.declare_parameter("port", 8080)
        s.declare_parameter("cmd_topic", "/cmd_vel_web")
        # Geometry MUST match rover_control's swerve_drive_controller
        # (config/controller.yaml), which does the IK. Note the axles are NOT symmetric about the
        # body origin: the suspension pivot sits 0.0735645 m behind chassis
        # centre, so front is +0.37305 and rear -0.52017. Rounding those to
        # +/-0.4466 silently breaks the Ackermann mapping below. Measured on
        # the rover: wheelbase 893.22 mm, track 704.15 mm centre to centre,
        # radius 112.5 mm over the treads.
        s.declare_parameter("x_front", 0.37305)
        s.declare_parameter("x_rear", -0.52017)
        s.declare_parameter("track_width", 0.70415)
        s.declare_parameter("wheel_radius", 0.1125)
        s.port = int(s.get_parameter("port").value)
        s.xf = float(s.get_parameter("x_front").value)
        s.xr = float(s.get_parameter("x_rear").value)
        s.L = s.xf - s.xr
        s.W = float(s.get_parameter("track_width").value)
        s.R = float(s.get_parameter("wheel_radius").value)

        # controller.py reports the mount joint as raw_joint = -physical,
        # because the assembly joint's rotation axis is -Z. And the wheel
        # drive axes are mirrored left/right, so a straight-line drive shows
        # alternating signs in /joint_states. Both are conventions of the
        # simulated drivetrain, not of the rover, so they are undone HERE for
        # display - otherwise the GUI draws every turn mirrored, which is
        # exactly how left and right end up reversed on screen.
        s.steer_display_sign = -1.0
        s.roll_sign = {"FL": -1.0, "FR": 1.0, "BL": -1.0, "BR": 1.0}

        # /cmd_vel_web is the HIGHEST-priority twist_mux input (110), above
        # both the joystick and autonomy: this console is the one input that is
        # always present, so taking the rover must never require unplugging
        # something first. twist_mux remains the sole publisher of the base controller's command.
        s.cmd_pub = s.create_publisher(Twist, s.get_parameter("cmd_topic").value, 10)
        # Manual jog: manual_steer_controller, switched in on demand.
        s.manual_pub = s.create_publisher(
            Float64MultiArray, f"/{MANUAL_CTRL}/commands", 10)
        s.active = set()

        s.create_subscription(JointState, "/joint_states", s._on_joints, 10)
        s.create_subscription(Odometry, "/odometry/local", s._on_odom, 10)
        s.create_subscription(Odometry, "/ground_truth/odom", s._on_truth, 10)

        s.list_cli = s.create_client(
            ListControllers, "/controller_manager/list_controllers")
        s.switch_cli = s.create_client(
            SwitchController, "/controller_manager/switch_controller")

        s.state = {
            "mode": "swerve",
            "joints": {},
            "odom": {"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0},
            "truth": None,
            "controllers": [],
            "armed": False,
            "estop": False,
            "log": [],
        }
        s.lock = threading.Lock()
        s.logbuf = deque(maxlen=300)
        s.create_timer(1.0, s._poll_controllers)
        s.log(f"sim GUI on http://0.0.0.0:{s.port}")

    # ------------------------------------------------------------- inputs --
    def _on_joints(s, msg: JointState):
        with s.lock:
            for i, name in enumerate(msg.name):
                e = s.state["joints"].setdefault(name, {})
                if i < len(msg.position):
                    e["position"] = msg.position[i]
                if i < len(msg.velocity):
                    e["velocity"] = msg.velocity[i]
                if i < len(msg.effort):
                    e["effort"] = msg.effort[i]

    @staticmethod
    def _yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _on_odom(s, msg: Odometry):
        with s.lock:
            s.state["odom"] = {
                "x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
                "yaw": s._yaw(msg.pose.pose.orientation),
                "vx": msg.twist.twist.linear.x, "vy": msg.twist.twist.linear.y,
                "wz": msg.twist.twist.angular.z,
            }

    def _on_truth(s, msg: Odometry):
        with s.lock:
            s.state["truth"] = {
                "x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
                "yaw": s._yaw(msg.pose.pose.orientation),
            }

    def _poll_controllers(s):
        if not s.list_cli.service_is_ready():
            return
        s.list_cli.call_async(ListControllers.Request()).add_done_callback(s._got)

    def _got(s, fut):
        try:
            res = fut.result()
        except Exception:
            return
        with s.lock:
            s.state["controllers"] = [
                {"name": c.name, "state": c.state, "type": c.type} for c in res.controller]
            active = {c.name for c in res.controller if c.state == "active"}
            s.active = active
            s.state["armed"] = BASE_CTRL in active or MANUAL_CTRL in active

    def log(s, msg, level="info"):
        s.logbuf.append({"t": time.time(), "level": level, "msg": msg})
        s.get_logger().info(msg)

    # ------------------------------------------------------- mode -> twist --
    def mode_twist(s, body: dict) -> Twist:
        """Turn a GUI command into a body twist.

        The simulated controller only understands (vx, vy, wz), so the mode
        kinematics happen here. See the module docstring for the derivation of
        the Ackermann case.
        """
        t = Twist()
        mode = body.get("mode", "swerve")
        if s.state["estop"]:
            return t                                   # all zeros

        if mode == "swerve":
            t.linear.x = float(body.get("vx", 0.0))
            t.linear.y = float(body.get("vy", 0.0))
            t.angular.z = float(body.get("omega", 0.0))
        elif mode == "spot":
            t.angular.z = float(body.get("omega", 0.0))
        elif mode == "crab":
            v = float(body.get("speed", 0.0))
            th = math.radians(float(body.get("heading_deg", 0.0)))
            t.linear.x = v * math.cos(th)
            t.linear.y = v * math.sin(th)
        elif mode == "ackermann":
            v = float(body.get("speed", 0.0))
            d = math.radians(float(body.get("steer_deg", 0.0)))
            if abs(d) < 1e-9 or abs(v) < 1e-9:
                t.linear.x = v
            else:
                # Rear wheels stay straight iff the ICR lies on the REAR AXLE.
                # A wheel at (px, py) moves at (vx - wz*py, vy + wz*px), so at
                # a rear wheel the lateral term is vy + wz*x_rear; setting that
                # to zero gives vy = -wz*x_rear. With a symmetric body that is
                # wz*L/2, but this rover's axles are NOT symmetric, so the
                # general form is required.
                wz = v * math.tan(d) / s.L
                t.linear.x = v
                t.linear.y = -wz * s.xr
                t.angular.z = wz
        return t

    def _switch(s, activate, deactivate):
        if not s.switch_cli.service_is_ready():
            return False
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.BEST_EFFORT
        s.switch_cli.call_async(req)
        s.active = (s.active - set(deactivate)) | set(activate)
        return True

    def send_cmd(s, body: dict):
        with s.lock:
            s.state["mode"] = body.get("mode", s.state["mode"])
        if MANUAL_CTRL in s.active:              # back from manual jogging
            s._switch([BASE_CTRL], [MANUAL_CTRL])
            s.log("manual jog -> swerve_drive_controller")
        s.cmd_pub.publish(s.mode_twist(body))

    def send_manual(s, angles_deg: dict):
        """Jog the steering directly. The GUI speaks PHYSICAL angles, so the
        display sign is re-applied on the way out."""
        if BASE_CTRL in s.active:                # both claim the steering joints
            s._switch([MANUAL_CTRL], [BASE_CTRL])
            s.log("swerve_drive_controller -> manual jog")
        m = Float64MultiArray()
        m.data = [s.steer_display_sign * math.radians(float(angles_deg.get(w, 0.0)))
                  for w in WHEELS]
        s.manual_pub.publish(m)

    # -------------------------------------------------------------- verbs --
    def set_estop(s, on: bool):
        with s.lock:
            s.state["estop"] = bool(on)
        s.cmd_pub.publish(Twist())                    # stop now, do not wait
        s.log("E-STOP" if on else "e-stop cleared", "warn")
        return True, "ok"

    def arm(s, on: bool):
        ok = (s._switch([BASE_CTRL], [MANUAL_CTRL]) if on
              else s._switch([], [BASE_CTRL, MANUAL_CTRL]))
        if not ok:
            return False, "controller_manager not available"
        s.log("ARMED" if on else "DISARMED")
        return True, "ok"

    def snapshot(s) -> dict:
        with s.lock:
            out = json.loads(json.dumps(
                {k: v for k, v in s.state.items() if k != "joints"}))
            joints = dict(s.state["joints"])
        wheels = []
        for i, w in enumerate(WHEELS):
            sj = joints.get(STEER_JOINTS[i], {})
            dj = joints.get(DRIVE_JOINTS[i], {})
            # Undo the simulated drivetrain's axis conventions so the GUI
            # shows PHYSICAL angles and speeds: wheels pointing left read
            # positive, and a straight-line drive shows four identical speeds.
            ang = s.steer_display_sign * math.degrees(sj.get("position", 0.0))
            vel = s.roll_sign[w] * dj.get("velocity", 0.0)
            wheels.append({
                "wheel": w,
                "angle_deg": ang,
                "wheel_rads": vel,
                "speed_ms": vel * s.R,
                "effort": dj.get("effort", 0.0),
            })
        out["wheels"] = wheels
        out["log"] = list(s.logbuf)[-40:]
        return out


# ============================================================================
#  WEBSOCKET  (stdlib, RFC 6455 - nothing to pip install on the robot)
# ============================================================================
_WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def ws_accept_key(k: str) -> str:
    return base64.b64encode(hashlib.sha1((k + _WS_MAGIC).encode()).digest()).decode()


def ws_send(sock, payload: bytes, opcode: int = 0x1) -> None:
    h = bytearray([0x80 | opcode])
    n = len(payload)
    if n < 126:
        h.append(n)
    elif n < (1 << 16):
        h.append(126); h += struct.pack("!H", n)
    else:
        h.append(127); h += struct.pack("!Q", n)
    sock.sendall(bytes(h) + payload)


def ws_recv(sock):
    def need(n):
        b = b""
        while len(b) < n:
            c = sock.recv(n - len(b))
            if not c:
                return None
            b += c
        return b
    head = need(2)
    if head is None:
        return None
    opcode = head[0] & 0x0F
    masked = head[1] & 0x80
    ln = head[1] & 0x7F
    if ln == 126:
        e = need(2)
        if e is None:
            return None
        ln = struct.unpack("!H", e)[0]
    elif ln == 127:
        e = need(8)
        if e is None:
            return None
        ln = struct.unpack("!Q", e)[0]
    mask = need(4) if masked else None
    if masked and mask is None:
        return None
    p = need(ln) if ln else b""
    if p is None:
        return None
    if masked:
        p = bytes(b ^ mask[i % 4] for i, b in enumerate(p))
    return opcode, p


class Handler(BaseHTTPRequestHandler):
    node: SimWebGui = None
    webdir: str = ""
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        # Nagle would batch these small, latency-critical writes for ~40 ms.
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def log_message(self, *_a):
        pass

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
        sock, node, stop = self.connection, self.node, threading.Event()

        def pump():
            while not stop.is_set():
                try:
                    ws_send(sock, json.dumps(json_safe(node.snapshot())).encode())
                except OSError:
                    return
                stop.wait(0.05)

        threading.Thread(target=pump, daemon=True).start()
        try:
            while True:
                f = ws_recv(sock)
                if f is None:
                    break
                op, payload = f
                if op == 0x8:
                    break
                if op == 0x9:
                    ws_send(sock, payload, opcode=0xA); continue
                if op != 0x1:
                    continue
                try:
                    body = json.loads(payload)
                except json.JSONDecodeError:
                    continue
                kind = body.get("t", "cmd")
                if kind == "cmd":
                    node.send_cmd(body)
                elif kind == "manual":
                    node.send_manual(body.get("angles", {}))
        except OSError:
            pass
        finally:
            stop.set()

    def do_GET(self):
        if self.path == "/ws":
            self._serve_ws()
        elif self.path in ("/", "/index.html"):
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
            self._send(400, json.dumps({"error": "bad json"})); return
        if self.path == "/api/cmd":
            self.node.send_cmd(body); self._send(200, json.dumps({"ok": True}))
        elif self.path == "/api/manual":
            self.node.send_manual(body.get("angles", {}))
            self._send(200, json.dumps({"ok": True}))
        elif self.path == "/api/estop":
            ok, m = self.node.set_estop(bool(body.get("on", True)))
            self._send(200, json.dumps({"ok": ok, "msg": m}))
        elif self.path == "/api/arm":
            ok, m = self.node.arm(bool(body.get("on", True)))
            self._send(200 if ok else 400, json.dumps({"ok": ok, "msg": m}))
        else:
            self._send(404, json.dumps({"error": "no such endpoint"}))


def main():
    rclpy.init()
    node = SimWebGui()
    Handler.node = node
    try:
        Handler.webdir = os.path.join(
            get_package_share_directory("rover_bringup"), "web_sim")
    except Exception:
        Handler.webdir = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "..", "web_sim")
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
