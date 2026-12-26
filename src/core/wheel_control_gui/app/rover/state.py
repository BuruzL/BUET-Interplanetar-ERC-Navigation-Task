"""Plain state records shared by the controller: motors, modules, command, test bench."""
from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Tuple

from .protocol import (
    fault_names,
)
from .config import (
    WHEELS,
    _per_wheel,
)

# ============================================================================
#  CONTROLLER
# ============================================================================
# Owns the bus, both motor groups, the control loop and the safety chain.
#
# Threads
#   rx      -- drains the bus and folds every reply into MotorState
#   control -- cfg.can.control_hz: kinematics -> position frames to the four
#              steering motors, speed (or torque) frames to the four drives
#   poll    -- cfg.can.poll_hz round-robin status reads
#
# Nothing is ever broadcast to id 0x00. Steering and drive are different motor
# models on one bus, so every parameter write is addressed to a single device
# id, looped over that group's ids only.
#
# Safety chain, in order:
#   1. estop            -> disable to all 8, latched until explicitly cleared
#   2. not enabled      -> disable to all 8, no motion commands sent
#   3. watchdog expired -> drive speeds forced to 0, steering angles held
#   4. brake held       -> commanded twist collapses to zero immediately and
#                          drive is held per drive.brake_mode
#   5. alignment gate   -> drive scaled by cos(steer error), and/or held at zero
#                          until every module is within safety.steer_ready_deg
#
# The whole of step 5, the module mirroring and the steering slew are the parts
# ported from the reference Unity controller.

VALID_MODES = ("swerve", "ackermann", "crab", "spin", "differential",
               "manual", "test")
# Modes the mode-cycle buttons walk through, in order.
CYCLE_MODES = ("swerve", "ackermann", "crab", "spin", "differential")


def move_towards(cur: float, target: float, max_delta: float) -> float:
    if abs(target - cur) <= max_delta:
        return target
    return cur + math.copysign(max_delta, target - cur)


@dataclass
class MotorState:
    can_id: int = 0
    online: bool = False
    last_rx: float = 0.0
    voltage_V: float = 0.0
    bus_current_A: float = 0.0
    iq_A: float = 0.0
    temperature_C: int = 0
    run_mode: int = 0
    fault_code: int = 0
    speed_rpm: float = 0.0          # drive: measured output rpm
    angle_deg: float = 0.0          # steer: measured angle, body frame
    raw_counts: int = 0
    target_angle_deg: float = 0.0
    target_rpm: float = 0.0
    target_iq_A: float = 0.0
    rx_count: int = 0

    def faults(self) -> List[str]:
        return fault_names(self.fault_code)


@dataclass
class ModuleState:
    """Per-module control state. target_angle_deg is the SLEWED target actually
    being commanded, which is what makes the rate limiter and the mirroring
    hysteresis work: both need to know where the module was told to be last
    tick, not where the solver would ideally like it."""
    target_angle_deg: float = 0.0
    steer_rate_deg_s: float = 0.0
    mirrored: bool = False
    target_speed_ms: float = 0.0
    commanded_speed_ms: float = 0.0   # after the alignment gate
    alignment: float = 1.0


@dataclass
class Command:
    mode: str = "swerve"
    vx: float = 0.0           # m/s, body forward
    vy: float = 0.0           # m/s, body left
    omega: float = 0.0        # rad/s, CCW positive
    steer_deg: float = 0.0    # ackermann steering-wheel position, degrees
    rear_ratio: float = -1.0  # <0 means "use geometry.ackermann_rear_ratio"
    heading_deg: float = 0.0  # crab heading
    speed: float = 0.0        # m/s, ackermann/crab throttle
    boost: bool = False
    brake: bool = False
    stamp: float = field(default_factory=time.monotonic)

    def as_dict(self) -> dict:
        return {"mode": self.mode, "vx": self.vx, "vy": self.vy,
                "omega": self.omega, "steer_deg": self.steer_deg,
                "rear_ratio": self.rear_ratio, "heading_deg": self.heading_deg,
                "speed": self.speed, "boost": self.boost, "brake": self.brake}


@dataclass
class TestState:
    """The test bench: every motor addressable on its own.

    Arming is per wheel and per axis, so any combination can be live at once --
    one steering motor alone, all four drives together, or a single module's
    steer and drive as a pair. Anything not armed holds its last steering
    target with its drive at zero, so the rest of the rover stays put.

    `selected` is only which wheel the settings panel is showing. It has no
    effect on what moves; that is entirely steer_on / drive_on.
    """
    selected: str = "FL"
    steer_on: Dict[str, bool] = field(default_factory=_per_wheel(False))
    drive_on: Dict[str, bool] = field(default_factory=_per_wheel(False))
    drive_mode: str = "speed"         # speed | torque | off
    angle: Dict[str, float] = field(default_factory=_per_wheel(0.0))
    rpm: Dict[str, float] = field(default_factory=_per_wheel(0.0))
    iq: Dict[str, float] = field(default_factory=_per_wheel(0.0))

    routine: str = ""                 # "" | steer_sweep | steer_step |
                                      # drive_ramp | drive_pulse
    amplitude_deg: float = 30.0
    target_rpm: float = 30.0
    period_s: float = 2.0
    cycles: int = 3
    started: float = 0.0
    cycles_done: int = 0

    def steer_armed(self) -> Tuple[str, ...]:
        return tuple(w for w in WHEELS if self.steer_on.get(w))

    def drive_armed(self) -> Tuple[str, ...]:
        return tuple(w for w in WHEELS if self.drive_on.get(w))

    def armed(self) -> Tuple[str, ...]:
        return tuple(w for w in WHEELS
                     if self.steer_on.get(w) or self.drive_on.get(w))

    def as_dict(self) -> dict:
        d = asdict(self)
        d["armed"] = list(self.armed())
        d["steer_armed"] = list(self.steer_armed())
        d["drive_armed"] = list(self.drive_armed())
        return d
