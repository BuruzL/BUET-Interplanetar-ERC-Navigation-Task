"""CAN protocol codec (Custom CAN Protocol Rev.3.07b0): frame encoders, reply decoder."""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import List, Optional, Tuple


# ============================================================================
#  PROTOCOL
# ============================================================================
# Custom CAN Communication Protocol Rev.3.07b0 -- frame codec.
#
# All multi-byte values are little-endian, standard 11-bit identifiers.
#
# Master->slave frames may be addressed to Dev_addr, (tx_id_flag | Dev_addr),
# 0x00 (broadcast, no reply) or 0xFF (public, every slave replies with its own
# id). Slave replies ALWAYS use StdID == Dev_addr.
#
# We send with (tx_id_flag | Dev_addr) so master traffic and slave replies are
# trivially separable on the bus -- which also means a loopback or echo of our
# own frames can never be mistaken for telemetry.
#
# Nothing in this file is ever broadcast to 0x00: the rover carries two
# different motor models on one bus, and a broadcast tuning write would push
# the steering gains onto the drive motors.
#
# Every command code lives in the Protocol dataclass rather than in a module
# constant, because firmware revisions move them. Edit them in the GUI under
# "CAN & protocol" and the whole codec follows.

RUN_MODES = {0: "OFF", 1: "VOLT", 2: "IQ", 3: "SPD", 4: "POS"}

FAULT_BITS = {
    0: "voltage", 1: "current", 2: "temperature", 3: "encoder",
    6: "hardware", 7: "software",
}

# Fault bits that mean "this motor's position reference may no longer be
# trustworthy" -- an encoder fault is that by definition, and a hardware fault
# is what a driver reports through exactly the failure mode a kill switch
# produces: power collapses while the rotor is not at rest, the motor board
# browns out and comes back with a fault latched, and there is no way for this
# server to tell from the CAN traffic alone whether the stored zero still
# means what it did a moment ago. Any of these on a STEERING motor holds
# homing untrusted until the operator makes an explicit call (Set Home, or
# acknowledge the drift). A drive motor reporting these matters for the same
# underlying event but has no "zero" to protect.
HOMING_AFFECTING_FAULT_BITS = (3, 6)


def fault_names(code: int) -> List[str]:
    if not code:
        return []
    return [n for bit, n in FAULT_BITS.items() if code & (1 << bit)]


@dataclass
class Reply:
    """One decoded slave reply. Only the fields the frame actually carried are set."""
    cmd: int
    dev_addr: int
    voltage_V: Optional[float] = None
    bus_current_A: Optional[float] = None
    iq_A: Optional[float] = None
    temperature_C: Optional[int] = None
    run_mode: Optional[int] = None
    fault_code: Optional[int] = None
    speed_rpm: Optional[float] = None
    angle_deg: Optional[float] = None        # single-turn absolute, 0..360
    multiturn_deg: Optional[float] = None    # signed, relative to stored home
    multiturn_counts: Optional[int] = None
    pole_pairs: Optional[int] = None
    torque_constant: Optional[float] = None
    gear_ratio: Optional[int] = None
    gain: Optional[float] = None
    brake_on: Optional[bool] = None
    raw: bytes = field(default=b"", repr=False)


@dataclass
class Protocol:
    """Wire constants. Every one of these is editable from the GUI.

    counts_per_rev is the encoder resolution the driver reports through the
    angle commands; tx_id_flag is the marker bit OR-ed into every master frame.
    """
    tx_id_flag: int = 0x100
    counts_per_rev: int = 16384

    reset: int = 0x00
    read_version: int = 0xA0
    read_iq: int = 0xA1
    read_speed: int = 0xA2
    read_angle: int = 0xA3
    read_fast: int = 0xA4            # temp + Iq + speed + single-turn angle
    read_status: int = 0xAE          # volt + current + temp + run mode + fault
    clear_faults: int = 0xAF
    read_motor_info: int = 0xB0      # pole pairs, torque constant, gear ratio
    set_home: int = 0xB1             # current position becomes home (persisted)
    max_speed_pos: int = 0xB2        # position-mode speed limit, 0.01 rpm
    max_iq: int = 0xB3               # speed/position-mode Iq limit, 0.001 A
    iq_ramp: int = 0xB4              # current-mode slew, 0.001 A/s
    accel: int = 0xB5                # speed-mode acceleration, 0.01 rpm/s
    pos_kp: int = 0xB6
    pos_ki: int = 0xB7
    spd_kp: int = 0xB8
    spd_ki: int = 0xB9
    torque: int = 0xC0
    speed: int = 0xC1
    pos_abs: int = 0xC2
    pos_rel: int = 0xC3
    go_home: int = 0xC4
    brake: int = 0xCE
    disable: int = 0xCF

    # ---- derived -----------------------------------------------------------
    @property
    def deg_per_count(self) -> float:
        return 360.0 / max(1, int(self.counts_per_rev))

    # ---- encoders ----------------------------------------------------------
    @staticmethod
    def read(cmd: int) -> bytes:
        """A bare command byte: every read, and every verb with no payload."""
        return bytes([cmd & 0xFF])

    def enc_speed_rpm(self, rpm: float) -> bytes:
        return bytes([self.speed]) + struct.pack("<i", _i32(rpm * 100))

    def enc_torque_A(self, amps: float) -> bytes:
        return bytes([self.torque]) + struct.pack("<i", _i32(amps * 1000))

    def enc_pos_abs_counts(self, counts: int) -> bytes:
        return bytes([self.pos_abs]) + struct.pack("<i", _i32(counts))

    def enc_pos_rel_counts(self, counts: int) -> bytes:
        return bytes([self.pos_rel]) + struct.pack("<i", _i32(counts))

    def enc_max_speed_pos(self, rpm: float) -> bytes:
        return bytes([self.max_speed_pos]) + struct.pack("<I", _u32(rpm * 100))

    def enc_max_iq(self, amps: float) -> bytes:
        return bytes([self.max_iq]) + struct.pack("<I", _u32(amps * 1000))

    def enc_accel(self, rpm_s: float) -> bytes:
        return bytes([self.accel]) + struct.pack("<I", _u32(rpm_s * 100))

    def enc_iq_ramp(self, a_s: float) -> bytes:
        return bytes([self.iq_ramp]) + struct.pack("<I", _u32(a_s * 1000))

    @staticmethod
    def enc_gain(cmd: int, value: float) -> bytes:
        return bytes([cmd & 0xFF]) + struct.pack("<f", float(value))

    def enc_brake(self, on: bool) -> bytes:
        return bytes([self.brake, 0x01 if on else 0x00])

    def enc_reset(self) -> bytes:
        return bytes([self.reset, 0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF])

    @property
    def gain_codes(self) -> Tuple[int, int, int, int]:
        return (self.pos_kp, self.pos_ki, self.spd_kp, self.spd_ki)

    # ---- decoder -----------------------------------------------------------
    def decode(self, dev_addr: int, data: bytes) -> Optional[Reply]:
        if not data:
            return None
        cmd = data[0]
        r = Reply(cmd=cmd, dev_addr=dev_addr, raw=bytes(data))
        n = len(data)
        dpc = self.deg_per_count
        try:
            if cmd in (self.read_status, self.disable) and n >= 8:
                r.voltage_V = struct.unpack_from("<H", data, 1)[0] * 0.01
                r.bus_current_A = struct.unpack_from("<H", data, 3)[0] * 0.01
                r.temperature_C = data[5]
                r.run_mode = data[6]
                r.fault_code = data[7]
            elif cmd == self.read_fast and n >= 8:
                r.temperature_C = data[1]
                r.iq_A = struct.unpack_from("<h", data, 2)[0] * 0.001
                r.speed_rpm = struct.unpack_from("<h", data, 4)[0] * 0.01
                r.angle_deg = struct.unpack_from("<H", data, 6)[0] * dpc
            elif cmd in (self.read_speed, self.speed) and n >= 5:
                r.speed_rpm = struct.unpack_from("<i", data, 1)[0] * 0.01
            elif cmd in (self.read_iq, self.torque) and n >= 5:
                r.iq_A = struct.unpack_from("<i", data, 1)[0] * 0.001
            elif cmd in (self.read_angle, self.pos_abs, self.pos_rel,
                         self.go_home) and n >= 7:
                r.angle_deg = struct.unpack_from("<H", data, 1)[0] * dpc
                counts = struct.unpack_from("<i", data, 3)[0]
                r.multiturn_counts = counts
                r.multiturn_deg = counts * dpc
            elif cmd == self.clear_faults and n >= 2:
                r.fault_code = data[1]
            elif cmd == self.read_motor_info and n >= 7:
                r.pole_pairs = data[1]
                r.torque_constant = struct.unpack_from("<f", data, 2)[0]
                r.gear_ratio = data[6]
            elif cmd in self.gain_codes and n >= 5:
                r.gain = struct.unpack_from("<f", data, 1)[0]
            elif cmd in (self.max_speed_pos, self.max_iq, self.accel,
                         self.iq_ramp) and n >= 5:
                r.gain = float(struct.unpack_from("<I", data, 1)[0])
            elif cmd == self.brake and n >= 2:
                r.brake_on = bool(data[1])
            elif cmd == self.set_home and n >= 3:
                r.gain = float(struct.unpack_from("<H", data, 1)[0])
            else:
                return r
        except struct.error:
            return None
        return r


def _i32(v: float) -> int:
    """Round to a signed 32-bit payload, saturating rather than wrapping."""
    try:
        n = int(round(float(v)))
    except (TypeError, ValueError):
        return 0
    return max(-2_147_483_648, min(2_147_483_647, n))


def _u32(v: float) -> int:
    try:
        n = int(round(float(v)))
    except (TypeError, ValueError):
        return 0
    return max(0, min(4_294_967_295, n))
