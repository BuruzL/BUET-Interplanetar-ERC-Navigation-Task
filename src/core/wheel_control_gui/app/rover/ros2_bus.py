"""RosBus: the Controller's bus, backed by ros2_control instead of can0.

Same three methods as RealBus / SimBus (send / recv / shutdown), so the whole
Controller -- kinematics, slew, mirroring, alignment gate, safety chain,
homing, test bench, RC -- runs unchanged. Frames are translated, not sent:

    0xC2 / 0xC3 position   -> steering joint command (joint path)
    0xC1 speed             -> drive joint command    (joint path)
    0xCF disable           -> hardware release latch (~/estop) once every motor is disabled
    0xB1 set home          -> ~/capture_zero          (all four steering motors)
    0xC4 go home           -> ~/go_home
    0xAF clear faults      -> ~/clear_faults
    0xB2 0xB3 0xB5 0xB6-B9 -> hardware-node parameters, then ~/push_params
    0xAE / 0xA1-0xA4 reads -> replies built from /joint_states + telemetry

Raw values use steadywin_hardware's own conversion (counts = (rad + offset) *
(invert ? -1 : 1) * 16384 / 2pi * gear), read from robot_description, so a
reply carries exactly the number the driver would have put on the bus and a
command reaches the driver as exactly the number the GUI meant.

Replies are only produced for motors the hardware reports online (or, on mock
hardware, whose joint is in /joint_states), so the GUI's offline detection
and recovery keep working.
"""
from __future__ import annotations

import math
import queue
import struct
import threading
import time
from typing import Dict, Optional

from .protocol import Protocol, _i32
from .transport import Frame

TWO_PI = 2.0 * math.pi
COUNTS = 16384


class RosBus:
    def __init__(self, proto: Protocol, bridge, steer_ids, drive_ids, cfg):
        self.p = proto
        self.b = bridge
        # re-evaluate the release latch when the GUI arms / disarms
        self.b.release_hook = self._update_release
        self.cfg = cfg
        self.steer_ids = [int(i) for i in steer_ids]
        self.drive_ids = [int(i) for i in drive_ids]
        self.tx_full = 0
        self.tx_dropped = 0
        self.drop_on_full = True
        self._rx: queue.Queue = queue.Queue(maxsize=4096)
        self._disabled: Dict[int, bool] = {i: True for i in self.steer_ids + self.drive_ids}
        self._gains: Dict[int, Dict[int, float]] = {}
        self._param_pending: Dict[str, float] = {}
        self._param_t = 0.0
        self._debounce: Dict[str, float] = {}
        self._warned = set()
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._worker, name="rosbus", daemon=True)
        self._t.start()
        missing = [i for i in self.steer_ids + self.drive_ids if i not in self.b.joint_map]
        if self.b.joint_map and missing:
            self.b.emit("error", f"ros2_control has no joint for CAN id(s) {missing} -- "
                                 "GUI ids and ros2_control.xacro disagree")

    # --------------------------------------------------------------- helpers
    def _spec(self, dev: int):
        return self.b.joint_map.get(dev)

    def _wheel_index(self, spec) -> Optional[int]:
        prefix = spec.name.split("_")[0]           # FL / FR / BL / BR
        order = {"FL": 0, "FR": 1, "BL": 2, "BR": 3}
        return order.get(prefix)

    def _joint(self, spec) -> Optional[dict]:
        j = self.b.joints.get(spec.name)
        if not j or time.monotonic() - j["t"] > 1.0:
            return None
        return j

    def _tel(self, spec) -> Optional[dict]:
        t = self.b.telemetry.get(spec.name)
        if not t or time.monotonic() - t.get("t", 0) > 1.5:
            return None
        return t

    def _online(self, spec) -> bool:
        tel = self._tel(spec)
        if tel is not None:
            # steadywin_hardware sends every KeyValue as a formatted float:
            # online is "1.000000" / "0.000000".
            v = str(tel.get("online", "0")).strip().lower()
            if v in ("true", "yes"):
                return True
            try:
                return float(v) > 0.5
            except ValueError:
                return False
        # Mock hardware has no telemetry: a live joint state is as good as it gets.
        return self.b.proc_mock and self._joint(spec) is not None

    def _zero_offset(self, spec) -> float:
        tel = self._tel(spec)
        try:
            return float(tel.get("zero_offset_rad", 0.0)) if tel else 0.0
        except ValueError:
            return 0.0

    def _rad_to_counts(self, spec, rad: float) -> int:
        v = rad + spec.offset + self._zero_offset(spec)
        if spec.invert:
            v = -v
        return _i32(v / TWO_PI * COUNTS * spec.gear)

    def _counts_to_rad(self, spec, counts: float) -> float:
        v = counts / COUNTS * TWO_PI / spec.gear
        if spec.invert:
            v = -v
        return v - spec.offset - self._zero_offset(spec)

    def _rads_to_rpm(self, spec, rads: float) -> float:
        rpm = rads * 60.0 / TWO_PI * spec.gear
        return -rpm if spec.invert else rpm

    def _rpm_to_rads(self, spec, rpm: float) -> float:
        rads = rpm / spec.gear * TWO_PI / 60.0
        return -rads if spec.invert else rads

    def _once(self, key: str, period: float = 0.5) -> bool:
        now = time.monotonic()
        if now - self._debounce.get(key, 0.0) < period:
            return False
        self._debounce[key] = now
        return True

    def _warn_once(self, key: str, msg: str):
        if key not in self._warned:
            self._warned.add(key)
            self.b.emit("warn", msg)

    # --------------------------------------------------------------- measured
    def _measured(self, spec):
        j = self._joint(spec)
        tel = self._tel(spec)
        pos = j["pos"] if j and j.get("pos") is not None else None
        vel = j["vel"] if j and j.get("vel") is not None else None
        if pos is None and tel:
            try:
                pos = float(tel.get("position_rad"))
            except (TypeError, ValueError):
                pos = None
        if vel is None and tel:
            try:
                vel = float(tel.get("velocity_rads"))
            except (TypeError, ValueError):
                vel = None
        counts = self._rad_to_counts(spec, pos or 0.0)
        rpm = self._rads_to_rpm(spec, vel or 0.0)

        def f(k, d=0.0):
            try:
                return float(tel.get(k, d)) if tel else d
            except (TypeError, ValueError):
                return d
        volt, amps, temp = f("voltage_V"), abs(f("current_A")), f("temperature_C")
        fault = int(f("fault_code"))
        mode = 0 if self._disabled.get(spec.can_id, True) else (4 if spec.is_steer else 3)
        return counts, rpm, volt, amps, temp, mode, fault

    def _single(self, counts: int) -> int:
        return int(counts) % COUNTS

    def _angle_frame(self, cmd: int, counts: int) -> bytes:
        return bytes([cmd]) + struct.pack("<Hi", self._single(counts), _i32(counts))

    def _status_frame(self, cmd: int, spec) -> bytes:
        counts, rpm, volt, amps, temp, mode, fault = self._measured(spec)
        return bytes([cmd]) + struct.pack(
            "<HHBBB", max(0, min(65535, int(volt * 100))), max(0, min(65535, int(amps * 100))),
            max(0, min(255, int(temp))), mode, max(0, min(255, fault)))

    def _reply(self, dev: int, data: bytes):
        try:
            self._rx.put_nowait(Frame(dev, data))
        except queue.Full:
            pass

    # ------------------------------------------------------------------- send
    def send(self, can_id: int, data: bytes) -> None:
        dev = can_id & 0xFF
        if not data:
            return
        spec = self._spec(dev)
        if spec is None:
            if self.b.joint_map:
                self._warn_once(f"noid{dev}", f"ros2_control: no joint for CAN id {dev}")
            return
        try:
            self._handle(dev, spec, data[0], data)
        except struct.error:
            pass

    def _handle(self, dev: int, spec, cmd: int, data: bytes):
        p = self.p
        idx = self._wheel_index(spec)
        online = self._online(spec)

        def u(fmt, off=1):
            return struct.unpack_from(fmt, data, off)[0]

        if cmd in (p.pos_abs, p.pos_rel):
            self._motion(dev)
            counts = float(u("<i"))
            if cmd == p.pos_rel:
                counts += self._measured(spec)[0]
            if spec.is_steer and idx is not None:
                with self.b.lock:
                    self.b.steer_cmd[idx] = self._counts_to_rad(spec, counts)
                self.b.steer_cmd_valid = True
            if online:
                self._reply(dev, self._angle_frame(cmd, self._measured(spec)[0]))
        elif cmd == p.speed:
            self._motion(dev)
            rpm = u("<i") * 0.01
            if not spec.is_steer and idx is not None:
                with self.b.lock:
                    self.b.wheel_cmd[idx] = self._rpm_to_rads(spec, rpm)
            if online:
                self._reply(dev, bytes([cmd]) + struct.pack("<i", _i32(self._measured(spec)[1] * 100)))
        elif cmd == p.torque:
            # ros2_control exposes no effort interface on this rover.
            self._warn_once("torque", "ros2_control: torque mode is not available "
                                      "(no effort interface) -- drive held at 0")
            if not spec.is_steer and idx is not None:
                with self.b.lock:
                    self.b.wheel_cmd[idx] = 0.0
            if online:
                self._reply(dev, bytes([cmd]) + struct.pack("<i", 0))
        elif cmd == p.go_home:
            self._motion(dev)
            if self._once("go_home"):
                self.b.call_hw("go_home")
            if online:
                self._reply(dev, self._angle_frame(cmd, self._measured(spec)[0]))
        elif cmd in (p.disable, p.brake):
            if not spec.is_steer and idx is not None:
                with self.b.lock:
                    self.b.wheel_cmd[idx] = 0.0
            if cmd == p.disable:
                self._disabled[dev] = True
                self._update_release()
                if online:
                    self._reply(dev, self._status_frame(cmd, spec))
            elif online:
                self._reply(dev, bytes([cmd, 0x01 if len(data) > 1 and data[1] else 0x00]))
        elif cmd == p.read_status:
            if online:
                self._reply(dev, self._status_frame(cmd, spec))
        elif cmd == p.read_fast:
            if online:
                counts, rpm, _, amps, temp, _, _ = self._measured(spec)
                self._reply(dev, bytes([cmd, max(0, min(255, int(temp)))]) + struct.pack(
                    "<hhH", 0, max(-32768, min(32767, int(rpm * 100))), self._single(counts)))
        elif cmd == p.read_angle:
            if online:
                self._reply(dev, self._angle_frame(cmd, self._measured(spec)[0]))
        elif cmd == p.read_speed:
            if online:
                self._reply(dev, bytes([cmd]) + struct.pack("<i", _i32(self._measured(spec)[1] * 100)))
        elif cmd == p.read_iq:
            if online:
                self._reply(dev, bytes([cmd]) + struct.pack("<i", 0))
        elif cmd == p.clear_faults:
            if self._once("clear_faults"):
                self.b.call_hw("clear_faults")
            if online:
                self._reply(dev, bytes([cmd, 0]))
        elif cmd == p.set_home:
            if self._once("capture_zero", 1.0):
                # steadywin_hardware refuses capture_zero unless the motors are
                # released: latch first, capture a moment later.
                self.b.set_release(True)
                threading.Timer(0.3, self.b.call_hw, args=("capture_zero",)).start()
                self.b.emit("info", "ros2_control: Set Home -> release, then capture_zero "
                                    "(0xB1 on all four steering motors)")
            if online:
                self._reply(dev, bytes([cmd]) + struct.pack("<H", 0))
        elif cmd == p.read_motor_info:
            if online:
                ratio = 36 if spec.is_steer else 9
                kt = 4.30 if spec.is_steer else 0.72
                self._reply(dev, bytes([cmd, 14]) + struct.pack("<f", kt) + bytes([ratio]))
        elif cmd in (p.max_speed_pos, p.max_iq, p.accel, p.iq_ramp):
            if len(data) >= 5:
                self._param(spec, cmd, u("<I"))
            if online:
                self._reply(dev, bytes(data[:5]))
        elif cmd in p.gain_codes:
            g = self._gains.setdefault(dev, {})
            if len(data) >= 5:
                g[cmd] = u("<f")
                self._param(spec, cmd, g[cmd])
            if online:
                self._reply(dev, bytes([cmd]) + struct.pack("<f", g.get(cmd, 0.0)))
        # reset / read_version / anything else: nothing to do in ros2_control

    def _motion(self, dev: int):
        """A motion command means the GUI has this motor enabled."""
        if self._disabled.get(dev, True):
            self._disabled[dev] = False
            self._update_release()

    def _update_release(self):
        """Latch the hardware release while EVERY motor is disabled -- the
        GUI's disabled / E-STOP state -- and clear it the moment any is used."""
        latched = all(self._disabled.values()) or not getattr(self.b, "gui_armed", False)
        if self.b.hw_node:
            self.b.set_release(latched)

    def _param(self, spec, cmd: int, raw: float):
        """Driver parameter frames -> steadywin_hardware ROS parameters."""
        p = self.p
        g = "steer" if spec.is_steer else "drive"
        name = None
        if cmd == p.max_speed_pos and spec.is_steer:
            name, val = "steer.pos_max_speed_rpm", raw * 0.01
        elif cmd == p.max_iq:
            name, val = f"{g}.max_iq_A", raw * 0.001
        elif cmd == p.accel and not spec.is_steer:
            name, val = "drive.accel_rpm_s", raw * 0.01
        elif cmd in (p.pos_kp, p.pos_ki) and spec.is_steer:
            name, val = f"steer.{'pos_kp' if cmd == p.pos_kp else 'pos_ki'}", raw
        elif cmd in (p.spd_kp, p.spd_ki):
            name, val = f"{g}.{'spd_kp' if cmd == p.spd_kp else 'spd_ki'}", raw
        if name is None:
            return
        self._param_pending[name] = max(0.0, float(val))
        self._param_t = time.monotonic()

    # ------------------------------------------------------------------- recv
    def _worker(self):
        """Flush parameter writes once the GUI's push burst has finished.

        The GUI pushes every driver parameter as soon as it connects, which
        can be before the drivetrain's hardware node exists. Keep them until
        it does (and until then re-apply the release latch the GUI asked for),
        so the gains in the GUI's config always reach the drivers."""
        while not self._stop.wait(0.1):
            if not self.b.hw_node:
                continue
            if self.b.hw_release_latched is None:
                self._update_release()
            if self._param_pending and time.monotonic() - self._param_t > 0.4:
                vals = dict(self._param_pending)
                if self.b.set_hw_params(vals):
                    self._param_pending = {}
                    time.sleep(0.2)
                    self.b.call_hw("push_params")
                    self.b.emit("info", f"ros2_control: pushed {len(vals)} driver parameter(s)")

    def recv(self, timeout: float = 0.05) -> Optional[Frame]:
        try:
            return self._rx.get(timeout=timeout)
        except queue.Empty:
            return None

    def shutdown(self) -> None:
        self._stop.set()

    def describe(self) -> str:
        where = "mock hardware" if self.b.proc_mock else "steadywin_hardware"
        return f"ros2_control ({where}{' @ ' + self.b.hw_node if self.b.hw_node else ''})"
