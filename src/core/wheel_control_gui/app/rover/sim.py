"""Simulated CAN bus and motors (--sim)."""
from __future__ import annotations

import queue
import struct
import threading
import time
from typing import Optional

from .protocol import (
    Protocol,
    _i32,
)
from .kinematics import (
    _clamp,
)
from .transport import (
    Frame,
)

class _SimMotor:
    def __init__(self, proto: Protocol, is_steer: bool):
        self.p = proto
        self.is_steer = is_steer
        self.mode = 0
        self.fault = 0
        self.counts = 0.0            # multi-turn position, counts
        self.target_counts = 0.0
        self.speed_rpm = 0.0
        self.target_rpm = 0.0
        self.target_iq = 0.0
        self.braked = False
        self.max_speed_pos_rpm = 60.0
        self.max_iq = 5.0
        self.accel = 200.0
        self.gains = {proto.pos_kp: 20.0, proto.pos_ki: 0.5,
                      proto.spd_kp: 0.08, proto.spd_ki: 0.002}
        self.t = time.monotonic()

    def step(self):
        now = time.monotonic()
        dt = min(0.1, now - self.t)
        self.t = now
        cpr = max(1, int(self.p.counts_per_rev))
        if self.braked:
            self.speed_rpm *= 0.4
        elif self.mode == 4:                     # position loop
            err = self.target_counts - self.counts
            max_cps = self.max_speed_pos_rpm / 60.0 * cpr
            v = _clamp(err * 6.0, -max_cps, max_cps)
            self.counts += v * dt
            self.speed_rpm = v / cpr * 60.0
        elif self.mode == 3:                     # speed loop
            dv = self.target_rpm - self.speed_rpm
            step = self.accel * dt
            self.speed_rpm += _clamp(dv, -step, step)
            self.counts += self.speed_rpm / 60.0 * cpr * dt
        elif self.mode == 2:                     # current loop: torque -> accel
            self.speed_rpm += self.target_iq * 40.0 * dt
            self.speed_rpm *= 0.995
            self.counts += self.speed_rpm / 60.0 * cpr * dt
        else:
            self.speed_rpm *= 0.85
            self.counts += self.speed_rpm / 60.0 * cpr * dt

    @property
    def iq(self) -> float:
        if self.mode == 2:
            return _clamp(self.target_iq, -self.max_iq, self.max_iq)
        return _clamp(self.speed_rpm * 0.03, -self.max_iq, self.max_iq)


class SimBus:
    """Answers on the same wire format a real driver board would."""

    def __init__(self, proto: Protocol, steer_ids, drive_ids):
        self.p = proto
        self.motors = {int(i): _SimMotor(proto, True) for i in steer_ids}
        self.motors.update({int(i): _SimMotor(proto, False) for i in drive_ids})
        self.tx_full = 0
        self._rx: queue.Queue = queue.Queue(maxsize=4096)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._physics, daemon=True)
        self._t.start()

    def _physics(self):
        while not self._stop.is_set():
            with self._lock:
                for m in self.motors.values():
                    m.step()
            time.sleep(0.01)

    def _reply(self, dev: int, data: bytes):
        try:
            self._rx.put_nowait(Frame(dev, data))
        except queue.Full:
            pass

    def send(self, can_id: int, data: bytes) -> None:
        dev = can_id & 0xFF
        m = self.motors.get(dev)
        if m is None or not data:
            return
        with self._lock:
            self._handle(dev, m, data[0], data)

    def _handle(self, dev: int, m: _SimMotor, cmd: int, data: bytes):
        p = self.p

        def u(fmt, off=1):
            return struct.unpack_from(fmt, data, off)[0]

        if cmd == p.speed:
            m.mode, m.target_rpm, m.braked = 3, u("<i") * 0.01, False
            self._reply(dev, bytes([cmd]) + struct.pack("<i", int(m.speed_rpm * 100)))
        elif cmd == p.pos_abs:
            m.mode, m.target_counts, m.braked = 4, float(u("<i")), False
            self._reply(dev, self._angle_frame(cmd, m))
        elif cmd == p.pos_rel:
            m.mode, m.braked = 4, False
            m.target_counts += float(u("<i"))
            self._reply(dev, self._angle_frame(cmd, m))
        elif cmd == p.go_home:
            m.mode, m.target_counts, m.braked = 4, 0.0, False
            self._reply(dev, self._angle_frame(cmd, m))
        elif cmd == p.torque:
            m.mode, m.target_iq, m.braked = 2, u("<i") * 0.001, False
            self._reply(dev, bytes([cmd]) + struct.pack("<i", int(m.iq * 1000)))
        elif cmd == p.disable:
            m.mode, m.target_rpm, m.target_iq = 0, 0.0, 0.0
            self._reply(dev, self._status_frame(cmd, m))
        elif cmd == p.read_status:
            self._reply(dev, self._status_frame(cmd, m))
        elif cmd == p.read_fast:
            self._reply(dev, bytes([cmd, 34]) + struct.pack(
                "<hhH", int(m.iq * 1000), int(m.speed_rpm * 100), self._single(m)))
        elif cmd == p.read_angle:
            self._reply(dev, self._angle_frame(cmd, m))
        elif cmd == p.read_speed:
            self._reply(dev, bytes([cmd]) + struct.pack("<i", int(m.speed_rpm * 100)))
        elif cmd == p.read_iq:
            self._reply(dev, bytes([cmd]) + struct.pack("<i", int(m.iq * 1000)))
        elif cmd == p.clear_faults:
            m.fault = 0
            self._reply(dev, bytes([cmd, 0]))
        elif cmd == p.set_home:
            m.counts, m.target_counts = 0.0, 0.0
            self._reply(dev, bytes([cmd]) + struct.pack("<H", 0))
        elif cmd == p.read_motor_info:
            ratio = 36 if m.is_steer else 9
            kt = 4.30 if m.is_steer else 0.72
            self._reply(dev, bytes([cmd, 14]) + struct.pack("<f", kt) + bytes([ratio]))
        elif cmd == p.max_speed_pos:
            m.max_speed_pos_rpm = u("<I") * 0.01
            self._reply(dev, bytes(data[:5]))
        elif cmd == p.max_iq:
            m.max_iq = u("<I") * 0.001
            self._reply(dev, bytes(data[:5]))
        elif cmd == p.accel:
            m.accel = u("<I") * 0.01
            self._reply(dev, bytes(data[:5]))
        elif cmd == p.iq_ramp:
            self._reply(dev, bytes(data[:5]))
        elif cmd in p.gain_codes:
            if len(data) >= 5:
                m.gains[cmd] = u("<f")
            self._reply(dev, bytes([cmd]) + struct.pack("<f", m.gains.get(cmd, 0.0)))
        elif cmd == p.brake:
            m.braked = bool(data[1]) if len(data) > 1 else False
            self._reply(dev, bytes([cmd, 0x01 if m.braked else 0x00]))
        elif cmd == p.reset:
            m.__init__(self.p, m.is_steer)  # noqa: PLC2801 - deliberate re-init

    def _single(self, m: _SimMotor) -> int:
        return int(m.counts) % max(1, int(self.p.counts_per_rev))

    def _angle_frame(self, cmd: int, m: _SimMotor) -> bytes:
        return bytes([cmd]) + struct.pack("<Hi", self._single(m),
                                          _i32(m.counts))

    @staticmethod
    def _status_frame(cmd: int, m: _SimMotor) -> bytes:
        return bytes([cmd]) + struct.pack(
            "<HHBBB", 2430, int(abs(m.iq) * 100),
            34 + int(abs(m.speed_rpm) / 40), m.mode, m.fault)

    def recv(self, timeout: float = 0.05) -> Optional[Frame]:
        try:
            return self._rx.get(timeout=timeout)
        except queue.Empty:
            return None

    def shutdown(self) -> None:
        self._stop.set()

    def describe(self) -> str:
        return "simulator (no hardware)"
