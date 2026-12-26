"""Swerve / ackermann / crab / spin / differential inverse kinematics."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

from .config import (
    RoverConfig,
    WHEELS,
)

# ============================================================================
#  KINEMATICS
# ============================================================================
# Inverse kinematics for a 4-module independent-steering rover, following the
# structure of the reference Unity controller: every mode funnels into the same
# module solver, which turns a chassis twist (vx forward, vy left, omega yaw)
# into a steer angle and a wheel speed per module.
#
# Body frame: x forward, y left, angles CCW-positive. A positive steering angle
# points the wheel to the left and a positive omega turns the rover left.
#
#       FL (+L/2, +W/2)      FR (+L/2, -W/2)
#       RL (-L/2, +W/2)      RR (-L/2, -W/2)
#
# Modes:
#
#   swerve        (vx, vy, omega), every module solved independently; omega is
#                 scaled by translation speed so it only ever arcs, never
#                 turns on the spot (swerve_arc_omega); yaw with no
#                 translation aims the modules for the arc (swerve_arc_aim);
#                 yaw only acts near fore-aft travel (swerve_yaw_window)
#   ackermann     car-like. One instant centre of rotation, placed by the
#                 rear-steer ratio, and every wheel aimed perpendicular to its
#                 own line to that centre -- so the modules never fight
#   crab         every module at one commanded angle, every wheel at one speed
#   spin          pure rotation, about the wheel centroid or the body origin;
#                 at rest the modules hold the spin pattern (spin_pose)
#   differential  skid steer: modules locked straight, sides differ in speed
#
# A module returns a DIRECTION (steerable=True) or an ANGLE (steerable=False).
# A direction may be expressed mirrored -- steer to angle+180 and drive
# backwards -- which is how a +-90 module reaches a rearward heading. An angle
# is commanded literally: Ackermann, differential and the centering sweep are
# never mirrored, because a road wheel at -170 degrees is not the same thing as
# one at +10 driving backwards.
#
# Mirror resolution itself lives in the controller, because it is stateful
# (hysteresis needs to remember what the module chose last time).

EPS = 1e-6


@dataclass
class ModuleTarget:
    angle_deg: float          # steering angle or direction, body frame
    speed_ms: float           # signed wheel ground speed
    steerable: bool = True    # True => angle is a direction, may be mirrored


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def wrap180(deg: float) -> float:
    """Fold an angle into (-180, 180]."""
    d = math.fmod(deg + 180.0, 360.0)
    if d < 0:
        d += 360.0
    return d - 180.0


def delta_angle(a: float, b: float) -> float:
    """Shortest signed rotation from a to b, degrees."""
    return wrap180(b - a)


def wheel_centroid(cfg: RoverConfig) -> Tuple[float, float]:
    pos = cfg.wheel_positions()
    return (sum(p[0] for p in pos.values()) / len(pos),
            sum(p[1] for p in pos.values()) / len(pos))


def axle_positions(cfg: RoverConfig) -> Tuple[float, float]:
    """Mean forward offset of the front and rear module pairs. Measured rather
    than assumed, because a chassis need not be symmetric about its origin."""
    pos = cfg.wheel_positions()
    mid = wheel_centroid(cfg)[0]
    front = [p[0] for p in pos.values() if p[0] >= mid]
    rear = [p[0] for p in pos.values() if p[0] < mid]
    fx = sum(front) / len(front) if front else mid + 0.3
    rx = sum(rear) / len(rear) if rear else mid - 0.3
    return fx, rx


def solve_swerve(cfg: RoverConfig, vx: float, vy: float, omega: float,
                 pivot: Tuple[float, float] = (0.0, 0.0),
                 ceiling: float = 0.0,
                 hold_threshold: float = 0.0,
                 prev: Optional[Dict[str, ModuleTarget]] = None
                 ) -> Dict[str, ModuleTarget]:
    """Generic module solver: v_i = v + omega x r_i, per module, about pivot.

    If any module exceeds `ceiling`, the whole set is scaled down by one factor
    so the commanded motion keeps its shape -- scaling modules individually
    would change the direction the rover travels, not just its speed.
    """
    pos = cfg.wheel_positions()
    idle = math.sqrt(vx * vx + vy * vy + omega * omega) < max(hold_threshold, EPS)

    fastest = 0.0
    vecs: Dict[str, Tuple[float, float]] = {}
    for w, (px, py) in pos.items():
        rx, ry = px - pivot[0], py - pivot[1]
        mvx = vx - omega * ry
        mvy = vy + omega * rx
        vecs[w] = (mvx, mvy)
        fastest = max(fastest, math.hypot(mvx, mvy))

    scale = 1.0
    if ceiling > EPS and fastest > ceiling:
        scale = ceiling / fastest

    # A module barely moving has no meaningful direction, so it holds its angle
    # rather than chasing the noise in atan2 of two near-zero numbers.
    steer_eps = max(abs(ceiling), 0.01) * 0.01

    out: Dict[str, ModuleTarget] = {}
    for w, (mvx, mvy) in vecs.items():
        mvx *= scale
        mvy *= scale
        speed = math.hypot(mvx, mvy)
        moving = (not idle) and speed > steer_eps
        if moving:
            angle = math.degrees(math.atan2(mvy, mvx))
        else:
            # Holding: `prev` must carry each module's RESOLVED commanded angle,
            # never a raw direction, because the result is returned with
            # steerable=False and so will be taken literally as an angle.
            angle = prev[w].angle_deg if prev and w in prev else 0.0
        out[w] = ModuleTarget(angle, 0.0 if idle else speed, steerable=moving)
    return out


def swerve_min_turn_radius(cfg: RoverConfig) -> float:
    """Tightest arc swerve mode may drive, metres from the body origin.

    Defaults to Ackermann's tightest four-wheel-steer turn, and is never less
    than the distance to the farthest wheel -- inside that the rotation centre
    is among the modules, which is a point turn in all but name.
    """
    r = float(cfg.motion.swerve_min_turn_radius_m or 0.0)
    if r <= EPS:
        front_x, rear_x = axle_positions(cfg)
        half_wb = max((front_x - rear_x) * 0.5, 1e-3)
        steer = math.radians(_clamp(cfg.geometry.ackermann_max_steer_deg, 1.0, 89.0))
        r = half_wb / math.tan(steer)
    footprint = max(math.hypot(px, py) for px, py in cfg.wheel_positions().values())
    return max(r, footprint)


def swerve_yaw_window(cfg: RoverConfig, vx: float, vy: float) -> float:
    """How much of the yaw input swerve honours for travel along (vx, vy).

    1 within motion.swerve_yaw_window_deg of forward or backward, falling
    linearly to 0 across motion.swerve_yaw_fade_deg beyond it: strafing
    sideways, yaw does nothing. The fade, rather than a cut, keeps the module
    angles continuous as the stick drifts across the edge of the band.
    """
    m = cfg.motion
    window = _clamp(float(m.swerve_yaw_window_deg), 0.0, 90.0)
    fade = max(float(m.swerve_yaw_fade_deg), 0.0)
    if window >= 90.0 - EPS:
        return 1.0
    off_axis = math.degrees(math.atan2(abs(vy), abs(vx)))   # 0 fore/aft, 90 sideways
    if off_axis <= window:
        return 1.0
    if fade <= EPS or off_axis >= window + fade:
        return 0.0
    return 1.0 - (off_axis - window) / fade


def swerve_arc_omega(cfg: RoverConfig, vx: float, vy: float, omega: float,
                     max_yaw: float) -> float:
    """Couple swerve's yaw to its translation, so swerve only ever arcs.

    Free (vx, vy, omega) lets the rotation centre slide into the chassis as the
    translation dies away with yaw still held: the modules swing from an arc to
    the point-turn pattern, mirror, and the rover does something nobody asked
    for. Scaling the yaw by speed / (min_radius * max_yaw) keeps the centre at
    least min_radius away, fades the turn out continuously as the rover slows,
    and leaves omega untouched once the rover is fast enough to carry it.
    Off the fore-aft axis the yaw is faded out by swerve_yaw_window.
    """
    if abs(max_yaw) <= EPS:
        return 0.0
    v = math.hypot(vx, vy)
    omega *= swerve_yaw_window(cfg, vx, vy)
    return omega * min(1.0, v / (swerve_min_turn_radius(cfg) * abs(max_yaw)))


def swerve_arc_aim(cfg: RoverConfig, ux: float, uy: float, omega: float,
                   max_yaw: float,
                   prev: Optional[Dict[str, ModuleTarget]] = None
                   ) -> Dict[str, ModuleTarget]:
    """Aim the modules for a swerve arc that has not started rolling yet.

    Yaw held with no translation steers the modules into the arc they will
    drive, wheels stopped, the way Ackermann aims before the throttle opens.
    (ux, uy) is the unit direction the arc will be driven in. The angles are
    the limit of swerve_arc_omega as the speed goes to zero -- the yaw
    fraction alone sets the radius -- so starting to drive does not move a
    module that is already aimed.
    """
    yaw = 0.0
    if abs(max_yaw) > EPS:
        yaw = _clamp(omega / abs(max_yaw), -1.0, 1.0)
    yaw *= swerve_yaw_window(cfg, ux, uy)
    k = yaw / swerve_min_turn_radius(cfg)
    out: Dict[str, ModuleTarget] = {}
    for w, (px, py) in cfg.wheel_positions().items():
        mvx, mvy = ux - k * py, uy + k * px
        if math.hypot(mvx, mvy) < 1e-9:
            angle = prev[w].angle_deg if prev and w in prev else 0.0
            out[w] = ModuleTarget(angle, 0.0, steerable=False)
        else:
            out[w] = ModuleTarget(math.degrees(math.atan2(mvy, mvx)), 0.0)
    return out


def solve_ackermann(cfg: RoverConfig, steer_norm: float, forward_speed: float,
                    rear_ratio: Optional[float] = None,
                    max_yaw: float = 10.0) -> Dict[str, ModuleTarget]:
    """Car-like steering, solved from one instant centre of rotation.

    steer_norm is the steering-wheel position, -1..1, scaled by
    geometry.ackermann_max_steer_deg. rear_ratio slides the centre along the
    chassis: 0 puts it on the rear axle (front wheels only steer), 1 puts it on
    the chassis midpoint (all four steer, turning circle halves).

    The angles are commanded whether or not the rover is rolling, so you can
    aim first and drive afterwards; only the wheel speeds follow the throttle.
    """
    g = cfg.geometry
    k = _clamp(g.ackermann_rear_ratio if rear_ratio is None else rear_ratio, 0.0, 1.0)
    steer_rad = math.radians(_clamp(steer_norm, -1.0, 1.0) * g.ackermann_max_steer_deg)

    front_x, rear_x = axle_positions(cfg)
    half_wb = max((front_x - rear_x) * 0.5, 1e-3)
    mid_x = (front_x + rear_x) * 0.5

    if abs(steer_rad) < 1e-4:
        return {w: ModuleTarget(0.0, forward_speed, steerable=False) for w in WHEELS}

    # Longitudinal position of the rotation centre relative to the wheelbase
    # midpoint. Solving delta_rear = -k * delta_front for the two axle centres
    # gives this: -half_wb at k = 0, zero at k = 1.
    centre_x = half_wb * (k - 1.0) / (1.0 + k)
    centre_y = (half_wb - centre_x) / math.tan(steer_rad)
    if abs(centre_y) < 1e-6:
        return {w: ModuleTarget(0.0, forward_speed, steerable=False) for w in WHEELS}

    # Yaw rate that gives the requested forward speed at the wheelbase midpoint.
    omega = _clamp(forward_speed / centre_y, -abs(max_yaw), abs(max_yaw))

    out: Dict[str, ModuleTarget] = {}
    for w, (px, py) in cfg.wheel_positions().items():
        dx = (px - mid_x) - centre_x
        dy = py - centre_y
        # Perpendicular to the line from the centre to this wheel. atan of the
        # ratio, not atan2 of the pair: the result must stay inside +-90, and a
        # right-hand turn makes dy negative, which atan2 would misread as a
        # rear-facing quadrant.
        safe_dy = dy if abs(dy) > 1e-4 else math.copysign(1e-4, dy or 1.0)
        angle = math.atan(-dx / safe_dy)
        # Signed wheel speed is the rotation velocity at this wheel projected
        # onto the direction the wheel now points. Done this way the inner
        # wheels stay correct even when the centre falls inside the track and
        # they have to roll backwards.
        wvx, wvy = -dy * omega, dx * omega
        speed = wvx * math.cos(angle) + wvy * math.sin(angle)
        out[w] = ModuleTarget(math.degrees(angle), speed, steerable=False)
    return out


# Crab's heading on entering the mode: dead sideways (+90 = left), so the
# modules turn for a strafe straight away instead of waiting for a heading.
CRAB_ENTRY_HEADING_DEG = 90.0


def snap_crab_heading(cfg: RoverConfig, heading_deg: float) -> float:
    """Fold a crab heading onto the nearest allowed axis.

    Applied here, in the kinematics, rather than only where a slider or a stick
    is read: every input path -- GUI, handset, keyboard, pad, a raw POST to
    /api/drive -- goes through solve(), so this is the one place that cannot be
    bypassed. motion.crab_snap_deg == 0 keeps the heading continuous.
    """
    step = abs(float(cfg.motion.crab_snap_deg or 0.0))
    lim = abs(float(cfg.steer.limit_deg))
    if step <= EPS:
        return _clamp(heading_deg, -lim, lim)
    snapped = round(float(heading_deg) / step) * step
    return _clamp(snapped, -lim, lim)


def solve_crab(cfg: RoverConfig, heading_deg: float,
               speed_ms: float) -> Dict[str, ModuleTarget]:
    """Every module at the same angle, every wheel at the same speed: the rover
    translates without changing heading. The angle is commanded directly, so the
    modules follow the heading control at zero speed too."""
    heading = snap_crab_heading(cfg, heading_deg)
    out = {}
    for w in WHEELS:
        lo, hi = cfg.steer_range(w)
        out[w] = ModuleTarget(_clamp(heading, lo, hi), speed_ms, steerable=False)
    return out


def solve_spin(cfg: RoverConfig, omega: float, ceiling: float = 0.0,
               hold_threshold: float = 0.0,
               prev: Optional[Dict[str, ModuleTarget]] = None
               ) -> Dict[str, ModuleTarget]:
    """Pure rotation. About the wheel centroid by default, so an asymmetric
    chassis still turns on the spot rather than about its base frame."""
    pivot = wheel_centroid(cfg) if cfg.geometry.spin_about_centroid else (0.0, 0.0)
    return solve_swerve(cfg, 0.0, 0.0, omega, pivot, ceiling, hold_threshold, prev)


def spin_pose(cfg: RoverConfig) -> Dict[str, ModuleTarget]:
    """The spin pattern with the wheels stopped: every module tangent to the
    spin circle, ready to turn the rover on the spot. Returned as directions,
    so the controller resolves each into range exactly as it does while
    spinning -- a CW and a CCW spin land on the same module angles."""
    return {w: ModuleTarget(t.angle_deg, 0.0)
            for w, t in solve_spin(cfg, 1.0).items()}


def solve_differential(cfg: RoverConfig, vx: float, omega: float,
                       ceiling: float = 0.0) -> Dict[str, ModuleTarget]:
    """Skid steer: modules locked straight, left and right sides differ in speed.

    Desaturated exactly as swerve is. Without that the yaw term alone can ask
    for more wheel speed than the wheels can deliver -- half the track times the
    yaw rate -- and the wheels just spin while the rover barely turns. Scaling
    the set preserves the ratio between the sides, which is the whole turn.
    """
    speeds = {w: vx - omega * py for w, (_px, py) in cfg.wheel_positions().items()}
    fastest = max((abs(s) for s in speeds.values()), default=0.0)
    scale = ceiling / fastest if (ceiling > EPS and fastest > ceiling) else 1.0
    return {w: ModuleTarget(0.0, s * scale, steerable=False)
            for w, s in speeds.items()}


def solve_centered() -> Dict[str, ModuleTarget]:
    """All modules straight and stopped: the idle centering sweep. Never
    mirrored -- straight means straight, not 180 degrees driving backwards."""
    return {w: ModuleTarget(0.0, 0.0, steerable=False) for w in WHEELS}


def solve(cfg: RoverConfig, mode: str, cmd: dict, ceiling: float = 0.0,
          prev: Optional[Dict[str, ModuleTarget]] = None) -> Dict[str, ModuleTarget]:
    """Dispatch on mode name. cmd carries whatever that mode needs."""
    g = cmd.get
    hold = cfg.motion.steer_hold_threshold_ms
    if mode == "swerve":
        return solve_swerve(cfg, g("vx", 0.0), g("vy", 0.0), g("omega", 0.0),
                            (0.0, 0.0), ceiling, hold, prev)
    if mode == "ackermann":
        return solve_ackermann(cfg, g("steer_deg", 0.0), g("speed", 0.0),
                               g("rear_ratio", None),
                               cfg.safety.max_body_omega_rads)
    if mode == "crab":
        return solve_crab(cfg, g("heading_deg", 0.0), g("speed", 0.0))
    if mode in ("spin", "spot"):
        return solve_spin(cfg, g("omega", 0.0), ceiling, hold, prev)
    if mode == "differential":
        return solve_differential(cfg, g("vx", 0.0), g("omega", 0.0), ceiling)
    return solve_centered()


# --- unit conversion --------------------------------------------------------
def ms_to_rpm(cfg: RoverConfig, wheel: str, speed_ms: float) -> float:
    """Wheel ground speed -> drive actuator output rpm, for one wheel."""
    circumference = 2.0 * math.pi * cfg.wheel_radius(wheel)
    if circumference < EPS:
        return 0.0
    return speed_ms / circumference * 60.0 * (cfg.drive.gear_ratio or 1.0)


def rpm_to_ms(cfg: RoverConfig, wheel: str, rpm: float) -> float:
    circumference = 2.0 * math.pi * cfg.wheel_radius(wheel)
    return rpm / 60.0 * circumference / (cfg.drive.gear_ratio or 1.0)


def max_wheel_speed_ms(cfg: RoverConfig) -> float:
    """Slowest wheel ceiling across the four, in m/s -- the honest limit for the
    whole rover, since desaturation scales the set to the worst module."""
    return min(rpm_to_ms(cfg, w, cfg.drive.limits.max_speed_rpm) for w in WHEELS)


def desaturate_rpm(cfg: RoverConfig, targets: Dict[str, ModuleTarget]
                   ) -> Dict[str, ModuleTarget]:
    """Second desaturation pass, against what the drive motors can actually
    turn. The solver already scaled to the motion envelope; this catches a
    motion envelope set higher than the hardware."""
    lim = cfg.drive.limits.max_speed_rpm
    worst = 0.0
    for w, t in targets.items():
        rpm = abs(ms_to_rpm(cfg, w, t.speed_ms))
        if rpm > lim + EPS:
            worst = max(worst, rpm / lim if lim > EPS else 0.0)
    if worst <= 1.0 + EPS:
        return targets
    return {w: ModuleTarget(t.angle_deg, t.speed_ms / worst, t.steerable)
            for w, t in targets.items()}
