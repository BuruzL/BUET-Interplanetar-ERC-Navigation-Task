"""Self tests: kinematics, control law, RC, and the whole server against the simulator."""
from __future__ import annotations

import errno
import json
import math
import os
import threading
import time
from typing import List, Optional

from .protocol import (
    Protocol,
)
from .config import (
    rc_switch,
    AXIS_ACTIONS,
    HOLD_ACTIONS,
    PRESS_ACTIONS,
    RC_CHANNELS,
    RcConfig,
    RoverConfig,
    WHEELS,
)
from .kinematics import (
    ModuleTarget,
    axle_positions,
    ms_to_rpm,
    solve_ackermann,
    solve_crab,
    solve_differential,
    solve_spin,
    solve_swerve,
    spin_pose,
    swerve_arc_aim,
    swerve_arc_omega,
    swerve_min_turn_radius,
    swerve_yaw_window,
    wheel_centroid,
    wrap180,
)
from .transport import (
    is_tx_full,
)
from .state import (
    ModuleState,
)
from .rc import (
    RcLink,
)
from .controller import (
    Controller,
)
from .api import (
    create_app,
)

# ============================================================================
#  SELF TEST
# ============================================================================
# Three suites, all run by `python3 main.py --self-test`:
#   * the kinematics, checked against the geometry they claim to implement
#   * the control-law pieces ported from the reference controller -- mirror
#     resolution with hysteresis, and the rate/acceleration-limited steering
#   * the whole server end to end against the built-in simulator: connect,
#     home, enable, drive every mode, run the per-wheel bench, re-number the
#     CAN bus, and read the telemetry back each time

_FAILS: List[str] = []


def _check(name, cond, detail=""):
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")
    if not cond:
        _FAILS.append(name)


def _near(a, b, tol=1e-3):
    return abs(a - b) <= tol


def _test_kinematics():
    cfg = RoverConfig()
    L, W = cfg.geometry.wheelbase_m, cfg.geometry.track_m

    t = solve_swerve(cfg, 1.0, 0.0, 0.0)
    _check("swerve straight: all modules 0 deg",
           all(_near(t[w].angle_deg, 0) for w in WHEELS))
    _check("swerve straight: all wheels +1 m/s",
           all(_near(t[w].speed_ms, 1.0) for w in WHEELS))

    t = solve_swerve(cfg, 0.0, 1.0, 0.0)
    _check("swerve strafe left: every module at 90 deg",
           all(_near(abs(t[w].angle_deg), 90) for w in WHEELS),
           f"{[round(t[w].angle_deg, 1) for w in WHEELS]}")

    t = solve_spin(cfg, 1.0)
    # The solver returns a travel DIRECTION; folding it into the module's +-90
    # travel (steer to the mirror, drive backwards) is the controller's job, so
    # compare the folded angle here.
    fold = lambda a: wrap180(a + 180.0) if abs(wrap180(a)) > 90 else wrap180(a)
    expect = math.degrees(math.atan2(L / 2, W / 2))
    _check("spin: FL tangent angle", _near(abs(fold(t["FL"].angle_deg)), expect, 0.5),
           f"FL={fold(t['FL'].angle_deg):.1f} FR={fold(t['FR'].angle_deg):.1f}")
    _check("spin: the two sides take opposite angles",
           fold(t["FL"].angle_deg) * fold(t["FR"].angle_deg) < 0,
           f"FL={fold(t['FL'].angle_deg):.1f} FR={fold(t['FR'].angle_deg):.1f}")
    _check("spin: all four wheel speeds equal in magnitude",
           _near(abs(t["FL"].speed_ms), abs(t["RR"].speed_ms)))

    t = solve_swerve(cfg, 4.0, 0.0, 0.0, ceiling=1.0)
    _check("swerve desaturates to the ceiling",
           all(_near(t[w].speed_ms, 1.0) for w in WHEELS),
           f"{[round(t[w].speed_ms, 2) for w in WHEELS]}")

    # Ackermann: every wheel must be perpendicular to its own line to one
    # shared rotation centre. Check that by intersecting two of them.
    t = solve_ackermann(cfg, 1.0, 1.0, rear_ratio=0.0)
    _check("ackermann k=0: rear wheels stay straight",
           _near(t["RL"].angle_deg, 0, 0.5) and _near(t["RR"].angle_deg, 0, 0.5),
           f"RL={t['RL'].angle_deg:.2f} RR={t['RR'].angle_deg:.2f}")
    _check("ackermann k=0: front wheels steer left",
           t["FL"].angle_deg > 1 and t["FR"].angle_deg > 1,
           f"FL={t['FL'].angle_deg:.1f} FR={t['FR'].angle_deg:.1f}")
    _check("ackermann: inner front wheel turns harder than the outer",
           abs(t["FL"].angle_deg) > abs(t["FR"].angle_deg),
           f"FL={t['FL'].angle_deg:.1f} FR={t['FR'].angle_deg:.1f}")

    t = solve_ackermann(cfg, 1.0, 1.0, rear_ratio=1.0)
    _check("ackermann k=1: rear counter-steers by the same amount as the front",
           _near(t["FL"].angle_deg, -t["RL"].angle_deg, 0.5),
           f"FL={t['FL'].angle_deg:.1f} RL={t['RL'].angle_deg:.1f}")

    t = solve_ackermann(cfg, 0.0, 0.8)
    _check("ackermann straight: all modules 0 deg and one speed",
           all(_near(t[w].angle_deg, 0) and _near(t[w].speed_ms, 0.8)
               for w in WHEELS))

    t = solve_differential(cfg, 1.0, 1.0)
    _check("differential: modules locked straight",
           all(_near(t[w].angle_deg, 0) for w in WHEELS))
    _check("differential: left side slower than right in a left turn",
           t["FL"].speed_ms < t["FR"].speed_ms,
           f"FL={t['FL'].speed_ms:.2f} FR={t['FR'].speed_ms:.2f}")

    t = solve_crab(cfg, 90.0, 0.0)
    _check("crab: modules hold the heading at zero speed",
           all(_near(t[w].angle_deg, 90) for w in WHEELS))

    # Per-module geometry must replace the rectangle entirely.
    cfg2 = RoverConfig()
    cfg2.geometry.use_module_positions = True
    cfg2.geometry.module_x = {"FL": 0.5, "FR": 0.5, "RL": -0.2, "RR": -0.2}
    cfg2.geometry.module_y = {"FL": 0.2, "FR": -0.2, "RL": 0.2, "RR": -0.2}
    fx, rx = axle_positions(cfg2)
    _check("per-module positions drive the axle solve",
           _near(fx, 0.5) and _near(rx, -0.2), f"front={fx} rear={rx}")
    _check("spin centroid follows the module positions",
           _near(wheel_centroid(cfg2)[0], 0.15), f"{wheel_centroid(cfg2)}")

    # No mode may ever ask for a module outside its travel, once resolved.
    worst = 0.0
    for vx in (-1, 0, 1):
        for vy in (-1, 0, 1):
            for om in (-1.5, 0, 1.5):
                for m in solve_swerve(cfg, vx, vy, om).values():
                    a = abs(wrap180(m.angle_deg))
                    worst = max(worst, min(a, 180 - a))
    _check("swerve: every direction is within 90 deg of an axis",
           worst <= 90.0 + 1e-6, f"worst={worst:.1f}")

    # Swerve arcs, it never turns on the spot: yaw is coupled to translation.
    r_min = swerve_min_turn_radius(cfg)
    reach = max(math.hypot(px, py) for px, py in cfg.wheel_positions().values())
    _check("swerve arc: tightest radius keeps the centre outside the wheels",
           r_min >= reach - 1e-9, f"r_min={r_min:.3f} farthest wheel={reach:.3f}")
    _check("swerve arc: no translation means no yaw",
           swerve_arc_omega(cfg, 0.0, 0.0, 1.5, 1.5) == 0.0)
    worst_r = min(math.hypot(vx, vy) / abs(swerve_arc_omega(cfg, vx, vy, om, 1.5))
                  for vx in (-1.0, -0.2, 0.05, 0.3, 1.0)
                  for vy in (-0.5, 0.0, 0.4)
                  for om in (-1.5, -0.3, 0.7, 1.5)
                  if abs(swerve_arc_omega(cfg, vx, vy, om, 1.5)) > 1e-9)
    _check("swerve arc: the rotation centre never comes inside r_min",
           worst_r >= r_min - 1e-6, f"tightest {worst_r:.3f} vs {r_min:.3f}")
    _check("swerve arc: fast enough, yaw passes through untouched",
           _near(swerve_arc_omega(cfg, 1.5 * r_min + 0.1, 0.0, 0.8, 1.5), 0.8))
    t = solve_swerve(cfg, 0.05, 0.0, swerve_arc_omega(cfg, 0.05, 0.0, 1.5, 1.5))
    _check("swerve arc: crawling with full yaw, every wheel still rolls forward",
           all(m.speed_ms > 0 and abs(m.angle_deg) < 90 for m in t.values()),
           f"{[(round(m.angle_deg, 1), round(m.speed_ms, 3)) for m in t.values()]}")
    cfg4 = RoverConfig()
    cfg4.motion.swerve_min_turn_radius_m = 2.0
    _check("swerve arc: the radius is configurable",
           _near(swerve_min_turn_radius(cfg4), 2.0))

    # Yaw with no translation aims the arc, wheels stopped -- at exactly the
    # angles the first crawl of that arc drives, so nothing moves on pull-away.
    for ux, uy in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0)):
        for om in (-1.5, -0.4, 0.9):
            aim = swerve_arc_aim(cfg, ux, uy, om, 1.5)
            v = 0.01
            crawl = solve_swerve(cfg, v * ux, v * uy,
                                 swerve_arc_omega(cfg, v * ux, v * uy, om, 1.5))
            off = max(abs(wrap180(aim[w].angle_deg - crawl[w].angle_deg))
                      for w in WHEELS)
            _check(f"swerve aim: ({ux:+.0f},{uy:+.0f}) yaw {om:+.1f} matches the crawl",
                   off < 1e-6 and all(t.speed_ms == 0.0 for t in aim.values()),
                   f"worst {off:.4f} deg")
    aim = swerve_arc_aim(cfg, 1.0, 0.0, 1.0, 1.5)
    _check("swerve aim: yaw left forward, fronts steer left and rears right",
           all(aim[w].angle_deg > 0 for w in ("FL", "FR"))
           and all(aim[w].angle_deg < 0 for w in ("RL", "RR"))
           and all(abs(t.angle_deg) < 90 for t in aim.values()),
           f"{[(w, round(t.angle_deg, 1)) for w, t in aim.items()]}")
    _check("swerve aim: no yaw aims straight along the travel",
           all(_near(t.angle_deg, 0.0)
               for t in swerve_arc_aim(cfg, 1.0, 0.0, 0.0, 1.5).values()))

    # Swerve yaw acts only near fore-aft travel: in full inside the band,
    # faded across the next, not at all strafing sideways.
    def at(deg):
        return math.cos(math.radians(deg)), math.sin(math.radians(deg))
    _check("yaw window: full yaw driving forward, backward and inside the band",
           all(_near(swerve_yaw_window(cfg, *at(d)), 1.0)
               for d in (0, 30, 180, -150, 150, -30)))
    _check("yaw window: no yaw strafing sideways or steeply diagonal",
           all(_near(swerve_yaw_window(cfg, *at(d)), 0.0)
               for d in (90, -90, 45, 135, -45, 60)))
    _check("yaw window: halfway across the fade, half the yaw",
           _near(swerve_yaw_window(cfg, *at(37.5)), 0.5))
    ws = [swerve_yaw_window(cfg, *at(d / 10.0)) for d in range(0, 901)]
    _check("yaw window: fades without a step",
           max(abs(a - b) for a, b in zip(ws, ws[1:])) < 0.01)
    _check("yaw window: strafing, yaw changes nothing at all",
           swerve_arc_omega(cfg, 0.0, 0.8, 1.5, 1.5) == 0.0
           and all(_near(t.angle_deg, 90.0)
                   for t in swerve_arc_aim(cfg, 0.0, 1.0, 1.5, 1.5).values()))
    cfg5 = RoverConfig()
    cfg5.motion.swerve_yaw_window_deg = 90.0
    _check("yaw window: 90 restores yaw in every direction",
           _near(swerve_yaw_window(cfg5, 0.0, 1.0), 1.0))

    # Spin at rest holds the spin pattern, wheels stopped.
    pose = spin_pose(cfg)
    spun = solve_spin(cfg, 0.8)
    _check("spin pose: the spin pattern with every wheel stopped",
           all(_near(pose[w].angle_deg, spun[w].angle_deg)
               and pose[w].speed_ms == 0.0 and pose[w].steerable for w in WHEELS),
           f"{[(w, round(t.angle_deg, 1)) for w, t in pose.items()]}")

    # Per-wheel radius must change the rpm that one wheel is asked for.
    cfg3 = RoverConfig()
    cfg3.geometry.wheel_radius_override["FL"] = 0.22
    _check("per-wheel radius halves that wheel's rpm for one ground speed",
           _near(ms_to_rpm(cfg3, "FL", 1.0), ms_to_rpm(cfg3, "FR", 1.0) / 2, 0.01),
           f"FL={ms_to_rpm(cfg3, 'FL', 1.0):.1f} FR={ms_to_rpm(cfg3, 'FR', 1.0):.1f}")


def _test_rover_profile():
    """The shipped defaults ARE this rover's wiring, so they get the same
    protection as anything else: a future edit that quietly renumbers a motor
    or flips a mounting sign fails here rather than on the hardware."""
    cfg = RoverConfig()

    _check("profile: steering CAN ids",
           cfg.steer.ids == {"FL": 6, "FR": 5, "RL": 7, "RR": 8},
           f"{cfg.steer.ids}")
    _check("profile: drive CAN ids",
           cfg.drive.ids == {"FL": 3, "FR": 4, "RL": 2, "RR": 1},
           f"{cfg.drive.ids}")
    _check("profile: left-hand drive motors are the mirrored pair",
           cfg.drive.invert == {"FL": True, "FR": False,
                                "RL": True, "RR": False},
           f"{cfg.drive.invert}")
    _check("profile: no steering motor is inverted",
           not any(cfg.steer.invert.values()), f"{cfg.steer.invert}")

    ids = [cfg.steer.ids[w] for w in WHEELS] + [cfg.drive.ids[w] for w in WHEELS]
    _check("profile: all eight device ids are distinct",
           len(set(ids)) == 8, f"{sorted(ids)}")
    _check("profile: no trim or speed scale baked in",
           not any(cfg.steer.trim_deg.values())
           and all(v == 1.0 for v in cfg.drive.speed_scale.values()))
    _check("profile: idle centring is on, as the reference has it",
           cfg.motion.idle_center_delay_s == 0.6,
           f"{cfg.motion.idle_center_delay_s}")
    _check("profile: config autosave is on",
           cfg.autosave is True)

    # A saved file must still win over the shipped profile, or a rover that has
    # been re-wired could never be corrected from the GUI.
    cfg.apply({"steer": {"ids": {"FL": 31}}})
    _check("profile: a saved config still overrides the defaults",
           cfg.steer.ids["FL"] == 31 and cfg.steer.ids["RR"] == 8,
           f"{cfg.steer.ids}")


def _test_control_law():
    """The pieces ported from the reference Unity controller."""
    cfg = RoverConfig()
    ctl = Controller(cfg, sim=True)

    # --- mirroring ------------------------------------------------------
    ang, spd = ctl._resolve_into_range("FL", 170.0, 1.0)
    _check("mirror: a rearward direction becomes -10 deg driving backwards",
           _near(ang, -10.0, 0.01) and _near(spd, -1.0),
           f"angle={ang:.1f} speed={spd:.2f}")
    _check("mirror: the module records that it is mirrored",
           ctl.modules["FL"].mirrored)

    # Once mirrored, a direction just inside the direct range must not flip
    # back until it is worth more than the hysteresis band.
    ctl.modules["FL"].mirrored = True
    ctl.modules["FL"].target_angle_deg = -10.0
    ang2, spd2 = ctl._resolve_into_range("FL", 176.0, 1.0)
    _check("mirror hysteresis: stays mirrored near the limit",
           ctl.modules["FL"].mirrored, f"angle={ang2:.1f}")

    ctl.modules["FR"].mirrored = False
    ctl.modules["FR"].target_angle_deg = 0.0
    ang3, spd3 = ctl._resolve_into_range("FR", 10.0, 1.0)
    _check("mirror: a reachable direction is taken directly",
           _near(ang3, 10.0, 0.01) and _near(spd3, 1.0) and
           not ctl.modules["FR"].mirrored, f"angle={ang3:.1f}")

    cfg.steer.allow_mirror = False
    ctl.modules["RL"].target_angle_deg = 0.0
    ang4, spd4 = ctl._resolve_into_range("RL", 170.0, 1.0)
    _check("allow_mirror off: the direction is clamped, not mirrored",
           _near(ang4, 90.0, 0.01) and _near(spd4, 1.0), f"angle={ang4:.1f}")
    cfg.steer.allow_mirror = True

    # --- steering slew ---------------------------------------------------
    cfg.steer.max_rate_deg_s = 240.0
    cfg.steer.accel_deg_s2 = 720.0
    mod = ctl.modules["RR"]
    mod.target_angle_deg = 0.0
    mod.steer_rate_deg_s = 0.0
    dt = 0.02
    first = ctl._slew_steer("RR", 90.0, dt)
    _check("steer slew: the first step is acceleration limited",
           first <= 720.0 * dt * dt * 1.5 + 1e-6, f"first step {first:.4f} deg")

    steps = 1
    while abs(mod.target_angle_deg - 90.0) > 0.05 and steps < 500:
        mod.target_angle_deg = ctl._slew_steer("RR", 90.0, dt)
        steps += 1
    _check("steer slew: reaches the target", _near(mod.target_angle_deg, 90.0, 0.05),
           f"{mod.target_angle_deg:.2f} deg in {steps} steps")
    _check("steer slew: takes at least the rate limit's time",
           steps * dt >= 90.0 / 240.0, f"{steps * dt:.2f} s")
    _check("steer slew: decelerates into the target rather than stopping dead",
           abs(mod.steer_rate_deg_s) < 240.0, f"final rate {mod.steer_rate_deg_s:.1f}")

    # --- the landing, which is what the wheel actually overshoots --------
    # Arriving at the target still moving fast is the defect: the motor is
    # always a tick or two behind the position stream, so whatever rate is
    # still commanded on the last tick is carried past zero.
    cfg.steer.max_rate_deg_s = 240.0
    cfg.steer.accel_deg_s2 = 720.0
    mod = ctl.modules["FL"]
    mod.target_angle_deg = 90.0
    mod.steer_rate_deg_s = 0.0
    rates, dt2 = [], 0.02
    for _ in range(400):
        mod.target_angle_deg = ctl._slew_steer("FL", 0.0, dt2)
        rates.append(mod.steer_rate_deg_s)
        if abs(mod.target_angle_deg) < 1e-9:
            break
    _check("slew: lands exactly on the target", _near(mod.target_angle_deg, 0.0, 1e-9),
           f"{mod.target_angle_deg:.6f} deg after {len(rates)} ticks")
    _check("slew: never overshoots the target",
           all(r <= 1e-9 for r in rates), "no positive rate while closing from +90")
    penultimate = abs(rates[-2]) if len(rates) > 1 else 0.0
    _check("slew: the last full tick before landing is gentle",
           penultimate < 30.0,
           f"{penultimate:.1f} deg/s -> {penultimate * dt2:.2f} deg of carry "
           f"per tick of motor lag")
    _check("slew: reaches full rate on the way",
           min(rates) < -200.0, f"peak {min(rates):.0f} deg/s")

    # --- holding a mirrored module --------------------------------------
    # The module that is driving backwards, or yawing on the outside of the
    # turn, is expressed mirrored: the DIRECTION is ~180 or ~-130 deg while the
    # module is commanded to 0 or +50. Hold the direction by mistake and it
    # gets taken literally as an angle, clamped to the travel limit, and the
    # wheel swings to +-90 before the centring sweep drags it back.
    cfg5 = RoverConfig()
    ctl5 = Controller(cfg5, sim=True)
    back = solve_swerve(cfg5, -0.5, 0.0, 0.0, ceiling=1.5)
    _check("hold: driving backwards really is a 180 deg direction",
           _near(abs(wrap180(back["FR"].angle_deg)), 180.0, 0.5)
           or _near(abs(back["FR"].angle_deg), 180.0, 0.5),
           f"{back['FR'].angle_deg:.1f} deg")
    ang_b, spd_b = ctl5._resolve_into_range("FR", back["FR"].angle_deg,
                                            back["FR"].speed_ms)
    _check("hold: backwards resolves to straight with the wheel reversed",
           _near(ang_b, 0.0, 0.5) and spd_b < 0, f"{ang_b:.1f} deg, {spd_b:.2f} m/s")

    held = {w: ModuleTarget(ang_b if w == "FR" else 0.0, 0.0, False)
            for w in WHEELS}
    rel = solve_swerve(cfg5, 0.0, 0.0, 0.0, ceiling=1.5, prev=held)
    _check("hold: releasing backwards holds straight, not the raw 180",
           _near(rel["FR"].angle_deg, 0.0, 0.5), f"{rel['FR'].angle_deg:.1f} deg")

    yaw = solve_swerve(cfg5, 0.0, 0.0, -0.8, ceiling=1.5)
    ctl5.modules["FR"] = ModuleState()
    ang_y, _ = ctl5._resolve_into_range("FR", yaw["FR"].angle_deg,
                                        yaw["FR"].speed_ms)
    _check("hold: yawing right puts the outer module on the mirrored solution",
           abs(yaw["FR"].angle_deg) > 90.0 and abs(ang_y) < 90.0,
           f"direction {yaw['FR'].angle_deg:.1f} -> commanded {ang_y:.1f}")
    held_y = {w: ModuleTarget(ang_y if w == "FR" else 0.0, 0.0, False)
              for w in WHEELS}
    rel_y = solve_swerve(cfg5, 0.0, 0.0, 0.0, ceiling=1.5, prev=held_y)
    _check("hold: releasing a yaw holds the commanded angle, not the limit",
           _near(rel_y["FR"].angle_deg, ang_y, 0.5),
           f"{rel_y['FR'].angle_deg:.1f} deg (limit would be -90)")

    # --- per-wheel travel limits ----------------------------------------
    cfg.steer.min_deg["FL"] = -20.0
    cfg.steer.max_deg["FL"] = 20.0
    lo, hi = cfg.steer_range("FL")
    _check("per-wheel travel limits narrow the range", _near(lo, -20) and _near(hi, 20))
    ctl.modules["FL"].target_angle_deg = 0.0
    ctl.modules["FL"].mirrored = False
    ang5, _ = ctl._resolve_into_range("FL", 60.0, 1.0)
    _check("a direction outside a narrowed range is clamped to it",
           abs(ang5) <= 20.0 + 1e-6, f"angle={ang5:.1f}")

    # --- transmit pacing -------------------------------------------------
    # ENOBUFS is caused by frames that nothing ACKs, so what matters is how
    # many frames a parked or a dead rover puts on the bus.
    _check("enobufs: ENOBUFS is recognised however it is wrapped",
           is_tx_full(OSError(errno.ENOBUFS, "No buffer space available"))
           and is_tx_full(RuntimeError(
               "Failed to transmit: No buffer space available [Error Code 105]")))
    _check("enobufs: an unrelated error is not mistaken for it",
           not is_tx_full(OSError(errno.EAGAIN, "try again")))

    cfg6 = RoverConfig()
    ctl6 = Controller(cfg6, sim=True)
    for w in WHEELS:
        ctl6.steer[w].last_rx = time.monotonic()
        ctl6.steer[w].online = True

    sent = sum(1 for _ in range(50)
               if ctl6._should_transmit("steer", "FL", 12.0, cfg6.can.tx_deadband_deg))
    _check("pacing: an unchanging command is refreshed, not resent every tick",
           sent <= 2, f"{sent} frames for 50 identical commands")

    moved = sum(1 for i in range(20)
                if ctl6._should_transmit("steer", "FR", i * 5.0,
                                         cfg6.can.tx_deadband_deg))
    _check("pacing: a command that is actually moving goes out every tick",
           moved == 20, f"{moved}/20")

    # A motor that has gone quiet is probed, not hammered.
    ctl6.steer["RL"].last_rx = time.monotonic() - 10.0
    ctl6.steer["RL"].online = False
    probes = sum(1 for i in range(50)
                 if ctl6._should_transmit("steer", "RL", i * 5.0,
                                          cfg6.can.tx_deadband_deg))
    _check("pacing: a motor that stopped answering is probed, not hammered",
           probes <= 2, f"{probes} frames for 50 ticks at an offline motor")

    ctl6.drive["RR"].last_rx = 0.0          # never heard from: start-up
    ctl6.drive["RR"].online = False
    first = ctl6._should_transmit("drive", "RR", 0.0, cfg6.can.tx_deadband_rpm)
    _check("pacing: a motor not yet heard from is still commanded normally",
           first)

    # --- config merge ----------------------------------------------------
    cfg4 = RoverConfig()
    cfg4.apply({"steer": {"ids": {"FL": 21}},
                "can": {"protocol": {"speed": 0xD1}},
                "bindings": {"keyboard": {"boost": ["alt"]}}})
    _check("patch: one CAN id changes and the rest do not",
           cfg4.steer.ids["FL"] == 21 and cfg4.steer.ids["FR"] == 5,
           f"{cfg4.steer.ids}")
    _check("patch: a command code is editable",
           cfg4.can.protocol.speed == 0xD1 and cfg4.can.protocol.torque == 0xC0)
    _check("patch: one binding changes and the rest survive",
           cfg4.bindings["keyboard"]["boost"] == ["alt"]
           and cfg4.bindings["keyboard"]["drive_forward"] == ["w", "arrowup"])
    _check("patch: a re-encoded speed frame uses the new code",
           cfg4.can.protocol.enc_speed_rpm(10.0)[0] == 0xD1)
    _check("round trip: save/load keeps a patched tree",
           RoverConfig().to_dict()["can"]["protocol"]["speed"] == 0xC1)


def _free_port() -> int:
    import socket
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _test_api():
    import urllib.error
    import urllib.request
    import uvicorn

    port = _free_port()
    import tempfile
    cfg = RoverConfig()
    # Off for the mode checks, which hold a command and then read the modules
    # back: a sweep to straight would race them. The centring section below
    # switches it on deliberately.
    cfg.motion.idle_center_delay_s = 0.0
    # Never the real config.local.json: the suite deliberately writes junk ids.
    tmp_cfg = os.path.join(tempfile.mkdtemp(prefix="rover-selftest-"),
                           "config.local.json")
    ctl = Controller(cfg, sim=True, config_path=tmp_cfg)
    app = create_app(ctl, auto_connect=True, auto_home=False)
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port,
                                           log_level="critical"))
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()

    base = f"http://127.0.0.1:{port}"

    def call(path, body=None, method=None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(
            base + path, data=data, method=method or ("POST" if data else "GET"),
            headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=5) as r:
            return json.loads(r.read().decode())

    for _ in range(100):
        try:
            call("/api/state")
            break
        except Exception:
            time.sleep(0.1)

    def wheel(st, name):
        return next(w for w in st["wheels"] if w["wheel"] == name)

    def hold(seconds, body, path="/api/drive"):
        """Feed the same command for a while, as the browser does, then read
        the state back."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            call(path, body)
            time.sleep(0.05)
        return call("/api/state")

    st = call("/api/state")
    _check("api: connected to the simulator", st["connected"] and st["sim"])
    # Connecting must never WRITE a new zero -- that is what Set Home does,
    # and doing it by accident redefines zero at whatever angle the wheels are
    # standing. Trusting the zero already in the driver's flash is a different
    # thing entirely, and is what lets a power-up arm without ceremony.
    _check("api: connecting does NOT silently re-home the steering",
           not st["homed_explicitly"], "writing a new zero must be deliberate")
    _check("api: a rover whose steering is answering may arm without Set Home",
           st["homed"], "trust_driver_home makes a power-up plug-and-play")
    call("/api/home", {})
    _check("api: homing on request works", call("/api/state")["homed_explicitly"])
    _check("api: all eight motors online",
           all(w["steer"]["online"] and w["drive"]["online"] for w in st["wheels"]),
           f"rx={st['rx_count']}")

    _check("api: enable is accepted", call("/api/enable", {"on": True})["enabled"])

    call("/api/mode", {"mode": "swerve"})
    st = hold(2.0, {"mode": "swerve", "vx": 0.4, "vy": 0.0, "omega": 0.0})
    _check("swerve straight: modules near 0 deg",
           all(abs(wheel(st, w)["steer"]["angle"]) < 3 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")
    _check("swerve straight: all four wheels turning forward",
           all(wheel(st, w)["drive"]["rpm"] > 1 for w in WHEELS),
           f"{[wheel(st, w)['drive']['rpm'] for w in WHEELS]}")

    st = hold(3.0, {"mode": "swerve", "vx": 0.0, "vy": 0.35, "omega": 0.0})
    _check("swerve strafe: modules swing to 90 deg",
           all(abs(abs(wheel(st, w)["steer"]["angle"]) - 90) < 8 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")
    strafed = {w: wheel(st, w)["steer"]["angle"] for w in WHEELS}
    st = hold(2.0, {"mode": "swerve", "vx": 0.0, "vy": 0.35, "omega": 0.8})
    _check("swerve strafe: yaw on top of a strafe is ignored",
           all(abs(wheel(st, w)["steer"]["angle"] - strafed[w]) < 2 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")

    # Yaw alone in swerve is not a point turn: the modules aim for the arc,
    # Ackermann style, and nothing rolls until the rover is driven.
    hold(1.5, {"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": 0.0})
    st = hold(2.5, {"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": 0.8})
    _check("swerve: yaw with no translation aims the arc, fronts left rears right",
           all(wheel(st, w)["steer"]["angle"] > 3 for w in ("FL", "FR"))
           and all(wheel(st, w)["steer"]["angle"] < -3 for w in ("RL", "RR")),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")
    _check("swerve: yaw with no translation does not point-turn",
           all(abs(wheel(st, w)["drive"]["rpm"]) < 1 for w in WHEELS),
           f"{[wheel(st, w)['drive']['rpm'] for w in WHEELS]}")
    aimed = {w: wheel(st, w)["steer"]["angle"] for w in WHEELS}
    st = hold(1.5, {"mode": "swerve", "vx": 0.1, "vy": 0.0, "omega": 0.8})
    _check("swerve: pulling away on the aimed arc does not re-steer",
           all(abs(wheel(st, w)["steer"]["angle"] - aimed[w]) < 3 for w in WHEELS)
           and all(wheel(st, w)["drive"]["rpm"] > 0.5 for w in WHEELS),
           f"{[(wheel(st, w)['steer']['angle'], wheel(st, w)['drive']['rpm']) for w in WHEELS]}")

    call("/api/mode", {"mode": "spin"})
    st = hold(3.0, {"mode": "spin", "omega": 0.0})
    posed = {w: wheel(st, w)["steer"]["angle"] for w in WHEELS}
    _check("spin: entering the mode aims the modules, wheels stopped",
           posed["FL"] * posed["FR"] < 0
           and all(abs(posed[w]) > 10 for w in WHEELS)
           and all(abs(wheel(st, w)["drive"]["rpm"]) < 1 for w in WHEELS),
           f"{[(posed[w], wheel(st, w)['drive']['rpm']) for w in WHEELS]}")
    st = hold(3.0, {"mode": "spin", "omega": 0.8})
    fl, fr = wheel(st, "FL"), wheel(st, "FR")
    _check("spin: front modules take opposite angles",
           fl["steer"]["angle"] * fr["steer"]["angle"] < 0,
           f"FL={fl['steer']['angle']:.1f} FR={fr['steer']['angle']:.1f}")
    _check("spin: spinning does not re-steer the pre-aimed modules",
           all(abs(wheel(st, w)["steer"]["angle"] - posed[w]) < 3 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")

    call("/api/mode", {"mode": "ackermann"})
    st = hold(3.0, {"mode": "ackermann", "steer_deg": 30, "speed": 0.3})
    _check("ackermann: front wheels steer, rears counter-steer",
           wheel(st, "FL")["steer"]["angle"] > 3
           and wheel(st, "RL")["steer"]["angle"] < -3,
           f"FL={wheel(st, 'FL')['steer']['angle']:.1f} "
           f"RL={wheel(st, 'RL')['steer']['angle']:.1f}")

    call("/api/mode", {"mode": "crab"})
    st = hold(5.0, {"mode": "crab", "speed": 0.0})
    _check("crab: entering the mode turns every module sideways, wheels stopped",
           all(abs(wheel(st, w)["steer"]["angle"] - 90) < 6
               and abs(wheel(st, w)["drive"]["rpm"]) < 1 for w in WHEELS),
           f"{[(wheel(st, w)['steer']['angle'], wheel(st, w)['drive']['rpm']) for w in WHEELS]}")
    st = hold(6.0, {"mode": "crab", "heading_deg": 90, "speed": 0.3})
    _check("crab: every module at the same angle",
           all(abs(wheel(st, w)["steer"]["angle"] - 90) < 6 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")

    call("/api/mode", {"mode": "differential"})
    st = hold(2.0, {"mode": "differential", "vx": 0.3, "omega": 0.6})
    _check("differential: modules stay straight",
           all(abs(wheel(st, w)["steer"]["angle"]) < 3 for w in WHEELS))
    _check("differential: the two sides differ in speed",
           wheel(st, "FL")["drive"]["rpm"] < wheel(st, "FR")["drive"]["rpm"],
           f"FL={wheel(st, 'FL')['drive']['rpm']} "
           f"FR={wheel(st, 'FR')['drive']['rpm']}")

    # --- idle centring ----------------------------------------------------
    # This is the behaviour that was silently disabled: after the commands stop,
    # the modules must sweep back to straight on their own.
    call("/api/config", {"motion": {"idle_center_delay_s": 0.4,
                                    "velocity_slew_time_s": 0.05}},
         method="PATCH")
    call("/api/mode", {"mode": "swerve"})
    st = hold(3.0, {"mode": "swerve", "vx": 0.0, "vy": 0.35, "omega": 0.0})
    _check("centring: modules are off straight before the command stops",
           all(abs(wheel(st, w)["steer"]["angle"]) > 45 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")

    st = hold(3.0, {"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": 0.0})
    _check("centring: modules come back to 0 deg once idle",
           all(abs(wheel(st, w)["steer"]["angle"]) < 2 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")
    _check("centring: the sweep finishes and clears itself",
           not st["recentering"])

    # The reported bug: release after driving backwards, or after a yaw, and
    # the mirrored modules swing all the way to the travel limit first.
    def sweep_watch(drive_body, release_body, seconds=3.0):
        """Hold a command, then release it while watching every module angle."""
        hold(2.0, drive_body)
        seen = {w: [] for w in WHEELS}
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            call("/api/drive", release_body)
            st_ = call("/api/state")
            for w in WHEELS:
                seen[w].append(wheel(st_, w)["steer"]["angle"])
            time.sleep(0.05)
        return seen

    seen = sweep_watch({"mode": "swerve", "vx": -0.4, "vy": 0.0, "omega": 0.0},
                       {"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": 0.0})
    worst = max(max(abs(a) for a in seen[w]) for w in WHEELS)
    _check("release after reversing: no module leaves straight at all",
           worst < 5.0, f"largest angle seen anywhere {worst:.1f} deg")

    seen = sweep_watch({"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": -0.8},
                       {"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": 0.0},
                       seconds=4.0)
    # Yawing right, the right-hand modules are the mirrored pair. On release
    # each must walk monotonically back to zero from where it already was.
    bad = []
    for w in WHEELS:
        trace = seen[w]
        start = trace[0]
        if any(abs(a) > abs(start) + 5.0 for a in trace):
            bad.append(f"{w} started {start:.0f} peaked "
                       f"{max(trace, key=abs):.0f}")
    _check("release after a yaw: no module swings past where it started",
           not bad, "; ".join(bad) or
           f"finals {[round(seen[w][-1], 1) for w in WHEELS]}")
    _check("release after a yaw: every module ends at exactly zero",
           all(abs(seen[w][-1]) < 0.05 for w in WHEELS),
           f"{[round(seen[w][-1], 2) for w in WHEELS]}")
    _check("release after a yaw: nothing crosses through the far side",
           all(min(seen[w]) > -5.0 or max(seen[w]) < 5.0 for w in WHEELS),
           f"ranges {[(round(min(seen[w]),0), round(max(seen[w]),0)) for w in WHEELS]}")

    # Spin's rest pose is the spin pattern: releasing a spin leaves every
    # module exactly where it is, mirrored pair included, and the idle sweep
    # does not drag it to straight.
    call("/api/mode", {"mode": "spin"})
    seen = sweep_watch({"mode": "spin", "omega": -0.8},
                       {"mode": "spin", "omega": 0.0},
                       seconds=2.0)
    _check("spin release: every module holds the spin pose",
           all(max(seen[w]) - min(seen[w]) < 1.0 and abs(seen[w][-1]) > 10
               for w in WHEELS),
           f"ranges {[(round(min(seen[w]),1), round(max(seen[w]),1)) for w in WHEELS]}")
    # An explicit recentre still straightens it, and it stays straight until
    # the next spin command.
    call("/api/recenter", {})
    st = hold(3.0, {"mode": "spin", "omega": 0.0})
    _check("spin: an explicit recentre straightens the modules and they stay",
           all(abs(wheel(st, w)["steer"]["angle"]) < 2 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")
    call("/api/mode", {"mode": "swerve"})

    # A held brake holds the rover as it is, steering included.
    hold(1.5, {"mode": "swerve", "vx": 0.0, "vy": 0.35})
    st = hold(2.0, {"mode": "swerve", "vx": 0.0, "vy": 0.0, "brake": True})
    _check("centring: a held brake suppresses the sweep",
           all(abs(wheel(st, w)["steer"]["angle"]) > 45 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")
    st = hold(2.5, {"mode": "swerve", "vx": 0.0, "vy": 0.0, "brake": False})
    _check("centring: releasing the brake lets the sweep run",
           all(abs(wheel(st, w)["steer"]["angle"]) < 2 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")

    # Ackermann holds a steering POSITION, which must not read as idle.
    call("/api/mode", {"mode": "ackermann"})
    st = hold(3.0, {"mode": "ackermann", "steer_deg": 30, "speed": 0.0})
    _check("centring: a held steering angle at zero throttle is not idle",
           wheel(st, "FL")["steer"]["angle"] > 10,
           f"FL={wheel(st, 'FL')['steer']['angle']:.1f}")
    st = hold(2.5, {"mode": "ackermann", "steer_deg": 0, "speed": 0.0})
    _check("centring: releasing the steering lets it sweep back",
           all(abs(wheel(st, w)["steer"]["angle"]) < 2 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")

    # Manual jog commands an angle outright; the sweep must leave it alone.
    call("/api/mode", {"mode": "manual"})
    call("/api/steer/manual", {"wheel": "FL", "angle": 35})
    st = hold(3.0, {"mode": "manual"})
    _check("centring: manual jog is not pulled back to straight",
           abs(wheel(st, "FL")["steer"]["angle"] - 35) < 3,
           f"FL={wheel(st, 'FL')['steer']['angle']:.1f}")

    # The explicit recentre sweeps through the rate limiter rather than
    # snapping the drivers to their stored home.
    call("/api/mode", {"mode": "swerve"})
    hold(1.5, {"mode": "swerve", "vx": 0.0, "vy": 0.35})
    call("/api/recenter", {})
    mid = call("/api/state")
    st = hold(2.5, {"mode": "swerve", "vx": 0.0, "vy": 0.0})
    _check("recentre: the sweep is rate limited, not an instant jump",
           all(abs(wheel(mid, w)["steer"]["angle"]) > 2 for w in WHEELS),
           f"immediately after: {[wheel(mid, w)['steer']['angle'] for w in WHEELS]}")
    _check("recentre: every module reaches straight",
           all(abs(wheel(st, w)["steer"]["angle"]) < 2 for w in WHEELS),
           f"{[wheel(st, w)['steer']['angle'] for w in WHEELS]}")

    call("/api/config", {"motion": {"idle_center_delay_s": 0.0,
                                    "velocity_slew_time_s": 0.35}},
         method="PATCH")

    # --- brake ------------------------------------------------------------
    st = hold(1.0, {"mode": "differential", "vx": 0.3, "omega": 0.0,
                    "brake": True})
    _check("brake: drive commands collapse immediately",
           all(abs(wheel(st, w)["drive"]["target_rpm"]) < 1e-6 for w in WHEELS),
           f"{[wheel(st, w)['drive']['target_rpm'] for w in WHEELS]}")

    # --- test bench: every motor addressable on its own -------------------
    call("/api/mode", {"mode": "test"})
    off = {w: False for w in WHEELS}
    body = {"_test": True, "drive_mode": "speed",
            "steer_on": {**off, "RL": True}, "drive_on": {**off, "RL": True},
            "angle": {"RL": 40.0}, "rpm": {"RL": 25.0}}
    st = hold(3.0, body, "/api/test")
    _check("bench: the armed module reaches its angle",
           abs(wheel(st, "RL")["steer"]["angle"] - 40) < 6,
           f"RL={wheel(st, 'RL')['steer']['angle']:.1f}")
    _check("bench: the armed wheel spins",
           wheel(st, "RL")["drive"]["rpm"] > 5,
           f"RL={wheel(st, 'RL')['drive']['rpm']:.1f}")
    _check("bench: every other wheel stays still",
           all(abs(wheel(st, w)["drive"]["rpm"]) < 1 for w in ("FL", "FR", "RR")),
           f"{[wheel(st, w)['drive']['rpm'] for w in ('FL', 'FR', 'RR')]}")
    _check("bench: every other module holds its angle",
           all(abs(wheel(st, w)["steer"]["angle"]) < 3 for w in ("FL", "FR", "RR")),
           f"{[wheel(st, w)['steer']['angle'] for w in ('FL', 'FR', 'RR')]}")

    # Arming is per wheel AND per axis: one module's steering and a different
    # wheel's drive, at the same time, with nothing else moving.
    body = {"_test": True, "drive_mode": "speed",
            "steer_on": {**off, "FL": True}, "drive_on": {**off, "RR": True},
            "angle": {"FL": -35.0, "RR": 25.0}, "rpm": {"FL": 40.0, "RR": 30.0}}
    st = hold(3.0, body, "/api/test")
    _check("bench: steer-armed on one wheel, drive-armed on another",
           st["test"]["steer_armed"] == ["FL"] and st["test"]["drive_armed"] == ["RR"],
           f"steer={st['test']['steer_armed']} drive={st['test']['drive_armed']}")
    _check("bench: the steer-armed module moves",
           abs(wheel(st, "FL")["steer"]["angle"] + 35) < 6,
           f"FL={wheel(st, 'FL')['steer']['angle']:.1f}")
    _check("bench: a steer-armed wheel's drive stays at zero",
           abs(wheel(st, "FL")["drive"]["rpm"]) < 1,
           f"FL={wheel(st, 'FL')['drive']['rpm']:.1f}")
    _check("bench: the drive-armed wheel spins",
           wheel(st, "RR")["drive"]["rpm"] > 5,
           f"RR={wheel(st, 'RR')['drive']['rpm']:.1f}")
    _check("bench: a drive-armed wheel's module does not move",
           abs(wheel(st, "RR")["steer"]["angle"]) < 3,
           f"RR={wheel(st, 'RR')['steer']['angle']:.1f}")

    # A routine runs on whatever is armed for the axis it exercises.
    call("/api/test", {"_test": True, "steer_on": {**off, "FR": True},
                       "drive_on": off})
    call("/api/test/routine", {"kind": "steer_sweep",
                               "amplitude_deg": 30, "period_s": 1.0, "cycles": 0})
    seen = set()
    end = time.monotonic() + 2.5
    while time.monotonic() < end:
        call("/api/test", {"_test": True})
        seen.add(round(call("/api/state")["test"]["angle"]["FR"]))
        time.sleep(0.05)
    call("/api/test/routine/stop", {})
    _check("bench: a sweep routine moves the setpoint through a range",
           max(seen) - min(seen) > 30, f"span {min(seen)}..{max(seen)}")

    st = call("/api/state")
    _check("bench: the routine ran on the steer-armed wheel only",
           st["test"]["steer_armed"] == ["FR"], f"{st['test']['steer_armed']}")
    _check("bench: an unarmed wheel was left alone by the routine",
           abs(st["test"]["angle"]["RL"] - 40.0) < 1e-6,
           f"RL setpoint {st['test']['angle']['RL']}")

    res = call("/api/motor", {"group": "steer", "wheel": "FL", "action": "read"})
    _check("api: a single-motor verb is accepted", res.get("ok"))

    call("/api/test/stop", {})
    call("/api/enable", {"on": False})

    # --- re-numbering the bus --------------------------------------------
    res = call("/api/config", {"steer": {"ids": {"FL": 15}},
                               "drive": {"ids": {"FL": 11}}}, method="PATCH")
    _check("api: CAN ids are patchable",
           res["config"]["steer"]["ids"]["FL"] == 15
           and res["config"]["drive"]["ids"]["FL"] == 11)
    _check("api: re-numbering asks for a reconnect", res["reconnect_required"])
    call("/api/connect", {"auto_home": True})
    st = call("/api/state")
    _check("api: the re-numbered motors report on their new ids",
           wheel(st, "FL")["steer"]["id"] == 15
           and wheel(st, "FL")["drive"]["id"] == 11)
    for _ in range(40):
        st = call("/api/state")
        if wheel(st, "FL")["steer"]["online"]:
            break
        time.sleep(0.1)
    _check("api: telemetry follows the new ids",
           wheel(st, "FL")["steer"]["online"] and wheel(st, "FL")["drive"]["online"])

    # --- command codes ----------------------------------------------------
    res = call("/api/config", {"can": {"protocol": {"speed": 0xD1}}},
               method="PATCH")
    _check("api: a command code is patchable",
           res["config"]["can"]["protocol"]["speed"] == 0xD1)
    call("/api/config", {"can": {"protocol": {"speed": 0xC1}}}, method="PATCH")

    # --- autosave ---------------------------------------------------------
    # The rover's CAN ids must survive a restart without anyone remembering to
    # press a button.
    import os as _os
    save_path = ctl.config_path
    if _os.path.exists(save_path):
        _os.remove(save_path)
    call("/api/config", {"steer": {"ids": {"RR": 24}},
                         "steer_trim_probe": 1}, method="PATCH")
    call("/api/config", {"steer": {"trim_deg": {"RR": 3.25}}}, method="PATCH")
    for _ in range(40):
        if _os.path.exists(save_path):
            break
        time.sleep(0.1)
    _check("autosave: a plain PATCH writes config.local.json on its own",
           _os.path.exists(save_path), save_path)
    time.sleep(0.7)
    disk = json.load(open(save_path))
    _check("autosave: the new CAN id is on disk",
           disk["steer"]["ids"]["RR"] == 24, disk["steer"]["ids"])
    _check("autosave: a later edit is on disk too",
           disk["steer"]["trim_deg"]["RR"] == 3.25, disk["steer"]["trim_deg"])
    _check("autosave: a reload brings the saved ids back",
           call("/api/config/load", {})["config"]["steer"]["ids"]["RR"] == 24)
    _check("state reports the autosave status",
           call("/api/state")["autosave"] is True)

    call("/api/config", {"autosave": False}, method="PATCH")
    time.sleep(0.6)
    before = _os.path.getmtime(save_path)
    call("/api/config", {"steer": {"trim_deg": {"RR": 9.5}}}, method="PATCH")
    time.sleep(1.0)
    _check("autosave: turning it off stops the writes",
           _os.path.getmtime(save_path) == before)
    call("/api/config", {"autosave": True}, method="PATCH")
    _os.remove(save_path)

    # --- bus load, which is what ENOBUFS is really about -------------------
    # Count the frames the server actually puts on the wire in each state.
    class _Counting:
        def __init__(self, inner):
            self.inner, self.n, self.tx_full = inner, 0, 0
        def send(self, can_id, data):
            self.n += 1
            return self.inner.send(can_id, data)
        def recv(self, timeout=0.05):
            return self.inner.recv(timeout)
        def shutdown(self):
            return self.inner.shutdown()
        def describe(self):
            return self.inner.describe()

    # Earlier sections deliberately renumbered motors and left some of them
    # unanswered. What the server transmits depends on which motors are alive,
    # so put the bus back to a known-good state first.
    call("/api/config", {"steer": {"ids": {"FL": 6, "FR": 5, "RL": 7, "RR": 8}},
                         "drive": {"ids": {"FL": 3, "FR": 4, "RL": 2, "RR": 1}}},
         method="PATCH")
    call("/api/connect", {"auto_home": False})
    for _ in range(60):
        st = call("/api/state")
        if all(w["steer"]["online"] and w["drive"]["online"] for w in st["wheels"]):
            break
        time.sleep(0.1)
    _check("bus load: all eight motors answering before measuring",
           all(w["steer"]["online"] and w["drive"]["online"]
               for w in call("/api/state")["wheels"]))
    call("/api/home", {})

    counter = _Counting(ctl.bus)
    ctl.bus = counter

    _check("bus load: enabled for the measurement",
           call("/api/enable", {"on": True})["enabled"])
    call("/api/mode", {"mode": "swerve"})
    hold(2.0, {"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": 0.0})
    counter.n = 0
    hold(2.0, {"mode": "swerve", "vx": 0.0, "vy": 0.0, "omega": 0.0})
    parked = counter.n / 2.0
    # Was 8 command frames every control tick (400/s) plus the 40/s poller.
    _check("bus load: a parked rover is not resending the same command 50x/s",
           parked < 280, f"{parked:.0f} frames/s while parked (was ~440)")

    # Holding a STEADY velocity is a steady set of module angles and speeds, so
    # that compresses too and should. What must never be throttled is a command
    # that is actually changing, so sweep one.
    counter.n = 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        ph = (time.monotonic() - t0) * 3.0
        call("/api/drive", {"mode": "swerve", "vx": 0.3 * math.sin(ph),
                            "vy": 0.3 * math.cos(ph), "omega": 0.0})
        time.sleep(0.05)
    moving = counter.n / 2.0
    # The bar is a ratio, not an absolute count, because the absolute count is
    # set by how fast this test's own HTTP client can post commands and how
    # much CPU the machine has spare -- on a Jetson that lands around 320
    # frames/s, close enough to a 1.8x bar that ordinary jitter, or a couple of
    # extra comparisons per frame in the send path, decides it. What the check
    # is really for is that a MOVING command is not compressed the way a parked
    # one is, and the gap between 176 and ~315 says that plainly.
    _check("bus load: a changing command is never throttled",
           moving > parked * 1.6,
           f"{moving:.0f} frames/s while sweeping vs {parked:.0f} parked")

    call("/api/enable", {"on": False})
    time.sleep(0.5)
    counter.n = 0
    time.sleep(2.0)
    idle = counter.n / 2.0
    _check("bus load: a disabled rover repeats disable slowly, not every tick",
           idle < 120, f"{idle:.0f} frames/s while disabled "
                       f"(was 8 per tick = 400)")

    ctl.bus = counter.inner

    # --- a motor dropping off the bus --------------------------------------
    # Exactly what a kill switch looks like: the motors stop answering. This
    # section is about the disable half only -- auto-recover is exercised on
    # its own further down, and left on here it would reconnect the bus (a
    # real reconnect, threads and all) underneath everything that follows.
    call("/api/config", {"safety": {"auto_recover": False}}, method="PATCH")
    _check("motor loss: enabled to begin with",
           call("/api/enable", {"on": True})["enabled"])
    # Stop the simulated motor ANSWERING, which is what cutting its power
    # does. Clearing the online flag on its own is not enough and made this
    # check a race: the simulator keeps replying, the rx loop sets the flag
    # straight back, and whether the control loop gets to look in between
    # depends on thread timing -- which a change anywhere else can flip, in
    # either direction, and reliably enough to look like a real regression.
    rl_id = int(ctl.cfg.drive.ids["RL"])
    silenced = ctl.bus.motors.pop(rl_id, None)
    with ctl._lock:
        ctl.drive["RL"].online = False
        ctl.drive["RL"].last_rx = time.monotonic() - 60.0
    for _ in range(30):
        call("/api/drive", {"mode": "swerve", "vx": 0.2})
        if not call("/api/state")["enabled"]:
            break
        time.sleep(0.05)
    _check("motor loss: losing a motor disables the rover",
           not call("/api/state")["enabled"])

    call("/api/config", {"safety": {"disable_on_motor_loss": False}},
         method="PATCH")
    if silenced is not None:
        ctl.bus.motors[rl_id] = silenced
    with ctl._lock:
        ctl.drive["RL"].online = True
        ctl.drive["RL"].last_rx = time.monotonic()
    _check("motor loss: the behaviour can be turned off",
           call("/api/enable", {"on": True})["enabled"])
    call("/api/config", {"safety": {"disable_on_motor_loss": True}},
         method="PATCH")
    call("/api/enable", {"on": False})

    # --- resync on a fault that never goes fully offline --------------------
    # The kill-switch failure mode: the motor answers again well within
    # offline_after_s, so the "reappeared after being offline" resync path
    # never runs. A brand new fault code has to resync on its own, right there
    # in _fold, or the stale target snaps the wheel the instant the fault
    # clears -- that snap is the jerk this is all about.
    call("/api/enable", {"on": True})
    call("/api/mode", {"mode": "manual"})
    call("/api/steer/manual", {"wheel": "RL", "angle": 40})
    hold(1.5, {"mode": "manual"})
    st = call("/api/state")
    _check("resync-on-fault: the module actually reached 40 deg first",
           abs(wheel(st, "RL")["steer"]["angle"] - 40) < 3,
           f"RL={wheel(st, 'RL')['steer']['angle']:.1f}")

    call("/api/steer/manual", {"wheel": "RL", "angle": -40})
    # The fault lands before the new -40 request has had any time to move the
    # wheel: holding the stale target would show up as a jump to -40 the
    # moment the fault clears; a working resync leaves it at ~40 instead.
    cid = int(ctl.cfg.steer.ids["RL"])
    with ctl.bus._lock:
        ctl.bus.motors[cid].fault = 1 << 6      # "hardware"
    ctl._send_steer("RL", Protocol.read(ctl.proto.read_status))
    for _ in range(40):
        st = call("/api/state")
        if wheel(st, "RL")["steer"]["faults"]:
            break
        time.sleep(0.05)
    _check("resync-on-fault: the fault was actually observed",
           bool(wheel(st, "RL")["steer"]["faults"]),
           wheel(st, "RL")["steer"]["faults"])
    _check("resync-on-fault: target snapped to measured, not to the new -40",
           abs(wheel(st, "RL")["steer"]["target"]
               - wheel(st, "RL")["steer"]["angle"]) < 1,
           f"target={wheel(st, 'RL')['steer']['target']:.1f} "
           f"measured={wheel(st, 'RL')['steer']['angle']:.1f}")
    _check("resync-on-fault: a hardware fault flags the wheel's home untrusted",
           "RL" in st["needs_rehome_ack"], st["needs_rehome_ack"])

    with ctl.bus._lock:
        ctl.bus.motors[cid].fault = 0
    call("/api/faults/clear", {})

    # --- homing-affecting fault blocks Enable until a decision is made ------
    call("/api/enable", {"on": False})
    _check("drift: Enable is refused while a wheel's home is untrusted",
           not call("/api/enable", {"on": True})["enabled"])

    res = call("/api/faults/acknowledge", {})
    _check("drift: acknowledging clears the flag without re-homing",
           res["needs_rehome_ack"] == [] and res["cleared"] == ["RL"], res)
    _check("drift: Enable is accepted once acknowledged",
           call("/api/enable", {"on": True})["enabled"])
    call("/api/enable", {"on": False})

    # Flag it again and re-home instead -- that has to clear it just as well.
    with ctl.bus._lock:
        ctl.bus.motors[cid].fault = 1 << 3      # "encoder"
    ctl._send_steer("RL", Protocol.read(ctl.proto.read_status))
    for _ in range(40):
        st = call("/api/state")
        if "RL" in st["needs_rehome_ack"]:
            break
        time.sleep(0.05)
    _check("drift: an encoder fault flags it too, not only hardware",
           "RL" in st["needs_rehome_ack"], st["needs_rehome_ack"])
    call("/api/home", {"wheel": "RL"})
    _check("drift: Set Home clears the flag for the wheel it homes",
           "RL" not in call("/api/state")["needs_rehome_ack"])
    with ctl.bus._lock:
        ctl.bus.motors[cid].fault = 0
    call("/api/faults/clear", {})
    call("/api/mode", {"mode": "swerve"})
    call("/api/enable", {"on": False})

    # --- gain capture: what makes a tuned feel survive a hard power cycle ---
    # connect() already ran capture_gains() once during test setup (that is
    # the automatic side of the feature), so the config already carries the
    # simulator's default gain here -- confirm that happened, then exercise
    # the rest starting from an explicitly cleared field.
    _check("gain capture: already ran automatically on connect",
           call("/api/config")["steer"]["limits"]["pos_kp"] == 20.0,
           call("/api/config")["steer"]["limits"]["pos_kp"])

    call("/api/config", {"steer": {"limits": {"pos_kp": 0.0}}}, method="PATCH")
    res = call("/api/gains/capture", {"group": "steer"})
    _check("gain capture: adopts the driver's live value for an unset gain",
           res["captured"].get("steer.pos_kp") == 20.0, res["captured"])
    _check("gain capture: config now carries it",
           res["config"]["steer"]["limits"]["pos_kp"] == 20.0)

    # A second capture must not clobber it, even if the "driver" changes.
    with ctl._lock:
        for cid2 in [ctl.cfg.steer.ids[w] for w in WHEELS]:
            ctl.bus.motors[cid2].gains[ctl.proto.pos_kp] = 99.0
    res2 = call("/api/gains/capture", {"group": "steer"})
    _check("gain capture: never overwrites a value it already set",
           "steer.pos_kp" not in res2["captured"]
           and call("/api/config")["steer"]["limits"]["pos_kp"] == 20.0,
           res2["captured"])

    # And a captured value has to be something push_all_params restores --
    # that is the actual mechanism that survives a kill-switch power cycle.
    fl_cid = int(ctl.cfg.steer.ids["FL"])
    with ctl._lock:
        ctl.bus.motors[fl_cid].gains[ctl.proto.pos_kp] = 0.0
    call("/api/config/push", {"group": "steer"})
    for _ in range(20):
        if ctl.bus.motors[fl_cid].gains.get(ctl.proto.pos_kp) == 20.0:
            break
        time.sleep(0.05)
    _check("gain capture: the captured value gets pushed back out on demand",
           ctl.bus.motors[fl_cid].gains[ctl.proto.pos_kp] == 20.0)

    # --- automatic recovery after the motors come back ---------------------
    # The whole reported workflow: kill the motors, the rover disables itself,
    # the motors come back, and it reconnects and re-enables on its own -- no
    # "press Connect then Enable" by hand.
    call("/api/config", {"safety": {"auto_recover": True,
                                    "auto_home_on_recover": False,
                                    "recovery_settle_s": 0.2}},
         method="PATCH")
    _check("recover: enabled to begin with",
           call("/api/enable", {"on": True})["enabled"])

    # Cut the "power": every motor stops answering at once.
    with ctl._lock:
        saved = dict(ctl.bus.motors)
        ctl.bus.motors.clear()
    disabled_at = None
    for _ in range(60):
        st = call("/api/state")
        if disabled_at is None and not st["enabled"]:
            disabled_at = list(st["lost_motors"])
        # Keep going until every wheel has been noticed, which can only happen
        # if tracking carries on running after the rover is already disabled.
        if disabled_at is not None and len(st["lost_motors"]) == len(WHEELS):
            break
        time.sleep(0.1)
    _check("recover: losing motors disables the rover",
           disabled_at is not None, f"lost when disabled={disabled_at}")
    _check("recover: it keeps tracking what is missing while disabled",
           len(st["lost_motors"]) == len(WHEELS),
           f"{disabled_at} at the moment it disabled -> "
           f"{st['lost_motors']} once every wheel had been seen")

    # Every motor must have been told to disable while the power was out --
    # that is what makes a driver come back up switched off instead of live
    # and holding, and it is the step whose absence walked the zero.
    disable_code = ctl.proto.disable
    seen_disable = {w: 0 for w in WHEELS}

    class _WatchDisable:
        def __init__(self, inner):
            self.inner = inner
            self.tx_full = 0
            self.order = []          # what was sent, in order, once back
        def send(self, can_id, data):
            dev = can_id & 0xFF
            if data and data[0] == disable_code:
                for w in WHEELS:
                    if dev in (ctl.cfg.steer.ids[w], ctl.cfg.drive.ids[w]):
                        seen_disable[w] += 1
            if data:
                self.order.append((dev, data[0]))
            return self.inner.send(can_id, data)
        def recv(self, timeout=0.05):
            return self.inner.recv(timeout)
        def shutdown(self):
            return self.inner.shutdown()
        def describe(self):
            return self.inner.describe()

    watch = _WatchDisable(ctl.bus)
    ctl.bus = watch
    time.sleep(0.6)
    _check("recover: every motor is told to disable while the power is out",
           all(seen_disable[w] > 0 for w in WHEELS), dict(seen_disable))

    # Power back on. The recovery sequence has to be disable, home, connect,
    # enable -- home while the motors are still free, connect after it.
    watch.order.clear()
    call("/api/config", {"safety": {"auto_home_on_recover": True}},
         method="PATCH")
    with ctl._lock:
        ctl.bus.motors = watch.inner.motors
        watch.inner.motors.update(saved)
    got_back = False
    for _ in range(120):
        st = call("/api/state")
        if st["enabled"]:
            got_back = True
            break
        time.sleep(0.1)
    _check("recover: it reconnects and re-enables with no button pressed",
           got_back, f"enabled={st['enabled']} lost={st['lost_motors']} "
                     f"recovering={st['recovering']}")
    _check("recover: nothing is left marked lost afterwards",
           not call("/api/state")["lost_motors"])

    # The order, read straight off the wire: a disable, then set-home, and
    # only then the parameter pushes that a reconnect does.
    codes = [c for _dev, c in watch.order]
    _check("recover: something was actually sent during recovery", bool(codes))
    if disable_code in codes and ctl.proto.set_home in codes:
        first_disable = codes.index(disable_code)
        first_home = codes.index(ctl.proto.set_home)
        _check("recover: disable is sent before set-home",
               first_disable < first_home,
               f"disable at {first_disable}, set-home at {first_home}")
        # The reconnect comes after set-home, and connect() opens a brand new
        # bus object -- so this watcher, installed before recovery started,
        # cannot see the parameter pushes at all. That it saw the disable and
        # the set-home but no pushes is itself the evidence they came last.
        _check("recover: the reconnect happens after set-home",
               ctl.proto.max_iq not in codes and ctl.proto.accel not in codes,
               "no parameter pushes on the pre-recovery bus, so they went out "
               "on the one connect() opened afterwards")
    else:
        _check("recover: the sequence sent both a disable and a set-home",
               False, f"codes seen: {sorted(set(codes))}")
    # Deliberately NOT restoring ctl.bus here: connect() has already installed
    # a fresh, live one, and the bus this watcher wrapped was shut down as
    # part of that -- putting it back would leave the controller talking to a
    # simulator whose physics thread has stopped.

    # With auto-recover off it must stay down and say so.
    call("/api/config", {"safety": {"auto_recover": False}}, method="PATCH")
    with ctl._lock:
        saved = dict(ctl.bus.motors)
        ctl.bus.motors.clear()
    for _ in range(60):
        if not call("/api/state")["enabled"]:
            break
        time.sleep(0.1)
    with ctl._lock:
        ctl.bus.motors.update(saved)
    time.sleep(2.0)
    _check("recover: with auto-recover off it stays disabled",
           not call("/api/state")["enabled"])
    call("/api/enable", {"on": False})
    call("/api/config", {"safety": {"auto_recover": True}}, method="PATCH")

    # --- ackermann steering returns to zero when released -------------------
    # Hold the wheel over, let go, and it comes back to straight on its own --
    # the rover should not be left holding the last corner it was given.
    call("/api/config", {"motion": {"idle_center_delay_s": 0.0}},
         method="PATCH")
    call("/api/mode", {"mode": "ackermann"})
    call("/api/enable", {"on": True})
    st = hold(2.5, {"mode": "ackermann", "steer_deg": 30, "speed": 0.0})
    _check("ackermann release: the wheels take the steering angle",
           wheel(st, "FL")["steer"]["angle"] > 10,
           f"FL={wheel(st, 'FL')['steer']['angle']:.1f}")

    # What a released stick sends: the steering position is simply zero.
    st = hold(3.0, {"mode": "ackermann", "steer_deg": 0, "speed": 0.0})
    _check("ackermann release: letting go returns the wheels to straight",
           all(abs(wheel(st, w)["steer"]["angle"]) < 2 for w in WHEELS),
           f"{[round(wheel(st, w)['steer']['angle'], 1) for w in WHEELS]}")
    call("/api/config", {"motion": {"idle_center_delay_s": 0.6}},
         method="PATCH")
    call("/api/enable", {"on": False})

    # --- the full sequence on demand ---------------------------------------
    res = call("/api/recover", {})
    _check("recover on demand: accepted", res["ok"], res)
    for _ in range(80):
        st = call("/api/state")
        if st["enabled"] and not st["recovering"]:
            break
        time.sleep(0.1)
    _check("recover on demand: it ran the sequence and enabled",
           st["enabled"] and not st["recovering"],
           f"enabled={st['enabled']} recovering={st['recovering']}")
    call("/api/enable", {"on": False})

    # --- candump logger ----------------------------------------------------
    import re as _re
    import tempfile as _tf
    log_path = os.path.join(_tf.mkdtemp(prefix="rover-canlog-"), "trace.log")
    res = call("/api/can/log/start", {"path": log_path})
    _check("can log: starts on request", res["ok"] and res["enabled"], res)
    call("/api/enable", {"on": True})
    hold(1.0, {"mode": "swerve", "vx": 0.2})
    res = call("/api/can/log/stop", {})
    _check("can log: stops on request", not res["enabled"])
    _check("can log: it actually wrote frames", res["frames"] > 0, res)

    with open(log_path, encoding="ascii") as fh:
        lines = [ln.strip() for ln in fh if ln.strip()]
    _check("can log: the file has the frames it counted",
           len(lines) >= res["frames"] * 0.9, f"{len(lines)} lines")
    # Exactly the shape candump -L writes, so canplayer can read it back.
    pattern = _re.compile(r"^\(\d+\.\d{6}\) \S+ [0-9A-F]{3}#[0-9A-F]*$")
    bad = [ln for ln in lines[:200] if not pattern.match(ln)]
    _check("can log: every line is in candump -L format", not bad,
           bad[:2] if bad else lines[0])
    _check("can log: both directions are present",
           any(int(ln.split()[2].split("#")[0], 16) & ctl.proto.tx_id_flag
               for ln in lines)
           and any(not (int(ln.split()[2].split("#")[0], 16)
                        & ctl.proto.tx_id_flag) for ln in lines),
           "master frames carry the tx flag, replies do not")
    call("/api/enable", {"on": False})

    res = call("/api/estop", {})
    _check("api: E-STOP latches", res["estop"])
    _check("api: enable is refused while latched",
           not call("/api/enable", {"on": True})["enabled"])
    call("/api/estop/clear", {})

    server.should_exit = True
    thread.join(timeout=5)


def _test_rc_bindings():
    """The RC defaults have to agree with the handset they were written for,
    and the switch windows have to be a partition -- two mode windows claiming
    one microsecond is a rover that changes its mind about which mode it is in
    while the knob sits still."""
    cfg = RoverConfig()
    b = cfg.bindings
    ax, sw = b["rc_axes"], b["rc_buttons"]

    _check("rc: the two gimbals land on the gamepad's two sticks",
           ax["axis_forward"]["channel"] == 3
           and ax["axis_strafe"]["channel"] == 4
           and ax["axis_yaw"]["channel"] == 1,
           "CH3=fwd CH4=strafe CH1=yaw")
    _check("rc: strafe and yaw are reversed, forward is not",
           not ax["axis_forward"]["invert"]
           and ax["axis_strafe"]["invert"] and ax["axis_yaw"]["invert"])
    _check("rc: boost and slow are on CH9 and CH10",
           sw["boost"][0]["channel"] == 9 and sw["slow"][0]["channel"] == 10)

    modes = ["mode_swerve", "mode_ackermann", "mode_crab", "mode_spin",
             "mode_differential", "mode_manual"]
    wins = [sw[m][0] for m in modes]
    _check("rc: M1-M6 are six windows on one channel",
           len({w["channel"] for w in wins}) == 1 and len(wins) == 6)
    _check("rc: the windows are contiguous and do not overlap",
           all(wins[i]["hi"] == wins[i + 1]["lo"] for i in range(5)),
           " ".join(f'{w["lo"]}-{w["hi"]}' for w in wins))
    # The browser tests lo <= us < hi, so every nominal step must fall in
    # exactly one window.
    for i, us in enumerate((1000, 1200, 1400, 1600, 1800, 2000)):
        hit = [m for m, w in zip(modes, wins) if w["lo"] <= us < w["hi"]]
        _check(f"rc: M{i + 1} at {us} us selects exactly one mode",
               hit == [modes[i]], str(hit))

    # Every action the GUI knows about needs a row, or it cannot be bound.
    for kind in ("keyboard", "buttons", "rc_buttons"):
        missing = [a for a in HOLD_ACTIONS + PRESS_ACTIONS
                   if a not in b[kind]]
        _check(f"bindings: every action has a {kind} row",
               not missing, str(missing))
    missing_ax = [a for a in AXIS_ACTIONS if a not in ax]
    _check("rc: every analogue action has an rc_axes row",
           not missing_ax, str(missing_ax))

    # A partial patch from the GUI has to land: _merge ignores keys that are
    # not already in the tree, so an action or a field missing from the
    # defaults would silently refuse to be rebound.
    cfg.apply({"bindings": {
        "rc_axes": {"axis_yaw": {"channel": 2, "invert": False, "mid": 1492}},
        "rc_buttons": {"estop": [{"channel": 7, "lo": 1700, "hi": 2100}]},
        "keyboard": {"slow": ["alt"]},
        "rc_enabled": False}})
    _check("rc: a partial axis patch merges",
           cfg.bindings["rc_axes"]["axis_yaw"]["channel"] == 2
           and cfg.bindings["rc_axes"]["axis_yaw"]["invert"] is False
           and cfg.bindings["rc_axes"]["axis_yaw"]["mid"] == 1492
           and cfg.bindings["rc_axes"]["axis_yaw"]["deadzone"] == 0.05,
           "untouched fields survive")
    _check("rc: a switch list patch replaces wholesale",
           cfg.bindings["rc_buttons"]["estop"] == [
               {"channel": 7, "lo": 1700, "hi": 2100}])
    _check("rc: slow can take a keyboard key",
           cfg.bindings["keyboard"]["slow"] == ["alt"])
    _check("rc: rc_enabled is a real toggle",
           cfg.bindings["rc_enabled"] is False)

    # A config written before RC existed must come back with the defaults
    # rather than an empty section.
    old = RoverConfig()
    old.bindings.pop("rc_axes", None)
    old.bindings.pop("rc_buttons", None)
    fresh = RoverConfig()
    fresh.apply({"bindings": old.bindings})
    _check("rc: a pre-RC config keeps the RC defaults",
           fresh.bindings["rc_axes"]["axis_forward"]["channel"] == 3)

    # An action added after someone saved a config has no row in their file, and
    # _merge drops a key that is not already in the tree -- so the GUI could send
    # the binding, get a 200 back, and have nothing bound. What saves it is that
    # a patch merges INTO the defaults, which do have the row. Stand in for an
    # old file by stripping the new actions out of one.
    old_file = RoverConfig().to_dict()
    for kind in ("keyboard", "buttons", "rc_buttons"):
        for act in ("enable", "disable"):
            old_file["bindings"][kind].pop(act, None)
    stale = RoverConfig()
    stale.apply(old_file)
    stale.apply({"bindings": {
        "keyboard": {"enable": ["g"], "disable": ["b"]},
        "buttons": {"enable": [11]},
        "rc_buttons": {"enable": [{"channel": 8, "lo": 1600, "hi": 2200}]}}})
    _check("bindings: an action added after the config was saved is bindable",
           stale.bindings["keyboard"]["enable"] == ["g"]
           and stale.bindings["keyboard"]["disable"] == ["b"]
           and stale.bindings["buttons"]["enable"] == [11]
           and stale.bindings["rc_buttons"]["enable"] == [
               {"channel": 8, "lo": 1600, "hi": 2200}])
    _check("bindings: loading an old file leaves the other bindings alone",
           stale.bindings["keyboard"]["drive_forward"] == ["w", "arrowup"]
           and stale.bindings["buttons"]["estop"] == [1])

    # The link itself: disabled must mean no thread and no stale channels.
    link = RcLink(lambda *_: None)
    link.configure(RcConfig(enabled=False))
    snap = link.snapshot()
    _check("rc: a disabled link reports off and no channels",
           snap["state"] == "off" and snap["age"] is None
           and all(c is None for c in snap["channels"]),
           str(snap["state"]))
    link.stop()


def _chans(**kw) -> List[Optional[int]]:
    """A frame of RC channels: _chans(ch3=2000) with the rest at centre."""
    out: List[Optional[int]] = [1500] * RC_CHANNELS
    for k, v in kw.items():
        out[int(k[2:]) - 1] = v
    return out


def _test_rc_mapping():
    """The handset is mapped here now, not in the browser, so this is where the
    sign conventions and the switch edges have to be checked."""
    ctl = Controller(RoverConfig(), sim=True)
    mp = ctl.rc_map

    # --- stick directions, in the terms a driver would use ----------------
    cases = [
        ("stick up  -> forward",      _chans(ch3=2000), "axis_forward", +1.0),
        ("stick down -> backward",    _chans(ch3=1000), "axis_forward", -1.0),
        ("stick left -> strafe left", _chans(ch4=1000), "axis_strafe",  +1.0),
        ("stick right -> strafe right", _chans(ch4=2000), "axis_strafe", -1.0),
        ("stick left -> yaw left",    _chans(ch1=1000), "axis_yaw",     +1.0),
        ("stick right -> yaw right",  _chans(ch1=2000), "axis_yaw",     -1.0),
    ]
    for label, ch, name, want in cases:
        got = mp.axis(ch, name)
        _check(f"rc map: {label}", _near(got, want, 0.01), f"{got:+.3f}")

    _check("rc map: centre is zero", mp.axis(_chans(ch3=1500), "axis_forward") == 0.0)
    _check("rc map: 8 us of jitter is inside the deadzone",
           mp.axis(_chans(ch3=1508), "axis_forward") == 0.0)
    _check("rc map: a channel below the floor is no signal, not full reverse",
           mp.axis(_chans(ch3=0), "axis_forward") == 0.0)
    _check("rc map: an unreported channel reads zero",
           mp.axis([None] * RC_CHANNELS, "axis_forward") == 0.0)
    # An off-centre gimbal must still give full travel both ways.
    ctl.cfg.bindings["rc_axes"]["axis_forward"].update(min=1100, mid=1480, max=1900)
    _check("rc map: an off-centre trim still reaches +1 and -1",
           _near(mp.axis(_chans(ch3=1900), "axis_forward"), 1.0, 0.01)
           and _near(mp.axis(_chans(ch3=1100), "axis_forward"), -1.0, 0.01)
           and mp.axis(_chans(ch3=1480), "axis_forward") == 0.0)
    ctl.cfg.bindings["rc_axes"]["axis_forward"].update(min=1000, mid=1500, max=2000)

    # --- switch edges ------------------------------------------------------
    ctl.set_mode("swerve")
    fired: List[str] = []
    mp._do = lambda a: fired.append(a)          # noqa: SLF001 - test seam
    mp.reset()
    # The knob is already on M4 when the link comes up: that is not a selection.
    mp.update(_chans(ch5=1600), 100.0)
    _check("rc map: the first frame arms without firing", fired == [], str(fired))
    mp.update(_chans(ch5=1600), 100.02)
    _check("rc map: a switch sitting still fires nothing", fired == [], str(fired))
    mp.update(_chans(ch5=1200), 100.04)
    _check("rc map: moving the knob fires once", fired == ["mode_ackermann"],
           str(fired))
    mp.update(_chans(ch5=1200), 100.06)
    _check("rc map: holding it there does not re-fire",
           fired == ["mode_ackermann"], str(fired))

    # --- commands per mode -------------------------------------------------
    ctl2 = Controller(RoverConfig(), sim=True)
    mp2 = ctl2.rc_map
    ctl2.rc_driving = True                      # so set_command(source="rc") lands
    ctl2.set_mode("swerve")
    mp2.update(_chans(ch3=2000), 200.0)
    c = ctl2.command
    m = ctl2.cfg.motion
    want_vx = m.max_linear_speed_ms * mp2.scale
    _check("rc map: full forward in swerve commands the scaled ceiling",
           _near(c.vx, want_vx, 0.02), f"vx={c.vx:.3f} want {want_vx:.3f}")

    # slow shrinks, boost grows, and boost wins if both are somehow held
    mp2.update(_chans(ch3=2000, ch10=2000), 200.02)
    _check("rc map: slow scales the command down",
           _near(ctl2.command.vx, want_vx * m.slow_multiplier, 0.02),
           f"vx={ctl2.command.vx:.3f}")
    mp2.update(_chans(ch3=2000, ch9=2000, ch10=2000), 200.04)
    _check("rc map: boost beats slow", ctl2.command.boost and not mp2.slow,
           f"vx={ctl2.command.vx:.3f}")

    ctl2.set_mode("ackermann")
    mp2.update(_chans(ch4=2000), 201.0)         # steering stick hard right
    cap = min(ctl2.cfg.steer.limit_deg, ctl2.cfg.geometry.ackermann_max_steer_deg)
    _check("rc map: the steering stick is a position, not a rate",
           _near(ctl2.command.steer_deg, -cap, 0.5),
           f"{ctl2.command.steer_deg:.1f} deg (limit {cap})")
    # letting go returns to straight at ackermann_return_deg_s
    for i in range(40):
        mp2.update(_chans(), 202.0 + i * 0.02)
    _check("rc map: letting the steering stick go comes back to straight",
           _near(ctl2.command.steer_deg, 0.0, 0.5),
           f"{ctl2.command.steer_deg:.2f} deg")

    # --- arbitration -------------------------------------------------------
    ctl3 = Controller(RoverConfig(), sim=True)
    ctl3.set_mode("swerve")
    ctl3.set_command({"vx": 0.4})
    _check("rc arb: the GUI drives when RC is not", _near(ctl3.command.vx, 0.4))
    ctl3.rc_driving = True
    ctl3.set_command({"vx": 0.9})
    _check("rc arb: the GUI is ignored while the handset is in control",
           _near(ctl3.command.vx, 0.4), f"vx={ctl3.command.vx}")
    ctl3.set_command({"vx": 0.9}, source="rc")
    _check("rc arb: RC still drives", _near(ctl3.command.vx, 0.9))
    # and releasing must put the command down, not leave the last corner in
    ctl3._rc_release("test")                    # noqa: SLF001 - test seam
    _check("rc arb: releasing zeroes the command rather than holding it",
           ctl3.command.vx == 0.0 and ctl3.command.omega == 0.0
           and not ctl3.rc_driving)
    ctl3.set_command({"vx": 0.3})
    _check("rc arb: the GUI drives again once RC is gone",
           _near(ctl3.command.vx, 0.3))

    # --- the bench is not reachable from a handset -------------------------
    ctl3.rc_map._set_mode("test")               # noqa: SLF001 - test seam
    _check("rc map: the test bench cannot be selected from the handset",
           ctl3.command.mode != "test", ctl3.command.mode)


def _test_crab_snapping():
    """Crab translates along fixed axes only: straight ahead or dead sideways.

    A heading anyone can hold a stick at is a heading nobody can reproduce, so
    motion.crab_snap_deg quantises it. The snap lives in solve_crab, which
    every input path reaches, rather than only where a slider is read.
    """
    from rover.kinematics import snap_crab_heading, solve_crab

    cfg = RoverConfig()
    _check("crab: snaps to 90 by default", cfg.motion.crab_snap_deg == 90.0,
           str(cfg.motion.crab_snap_deg))

    for asked, want in [(0, 0), (10, 0), (44.9, 0), (45.1, 90), (70, 90),
                        (90, 90), (-10, 0), (-44.9, 0), (-45.1, -90),
                        (-90, -90), (120, 90), (-200, -90)]:
        got = snap_crab_heading(cfg, asked)
        _check(f"crab: {asked:+g} deg -> {want:+g}", _near(got, want, 0.01),
               f"{got:+.1f}")

    # Whatever the heading, every module must agree -- an unequal set is a yaw.
    for asked in (0, 37, 90, -90, 61):
        t = solve_crab(cfg, asked, 1.0)
        angles = {t[w].angle_deg for w in WHEELS}
        speeds = {round(t[w].speed_ms, 6) for w in WHEELS}
        _check(f"crab: all four modules agree at {asked:+g} deg", len(angles) == 1,
               str(sorted(angles)))
        _check(f"crab: all four wheels at one speed at {asked:+g} deg",
               len(speeds) == 1, str(sorted(speeds)))
        _check(f"crab: {asked:+g} deg lands on an axis",
               angles.pop() in (0.0, 90.0, -90.0))

    # Diagonals are a config change, not a code change.
    cfg.motion.crab_snap_deg = 45.0
    _check("crab: snap 45 allows the diagonals",
           _near(snap_crab_heading(cfg, 37), 45.0, 0.01))
    cfg.motion.crab_snap_deg = 0.0
    _check("crab: snap 0 restores a continuous heading",
           _near(snap_crab_heading(cfg, 37), 37.0, 0.01))
    _check("crab: snap 0 still clamps to the steering limit",
           _near(snap_crab_heading(cfg, 200), 90.0, 0.01))

    # The stored command has to be the snapped one, or the GUI shows a heading
    # the rover is not using.
    ctl = Controller(RoverConfig(), sim=True)
    ctl.set_mode("crab")
    _check("crab: entering the mode starts at the sideways heading",
           _near(ctl.command.heading_deg, 90.0, 0.01),
           f"{ctl.command.heading_deg:+.1f}")
    ctl.set_command({"mode": "crab", "heading_deg": 37.0, "speed": 0.0})
    _check("crab: set_command stores the snapped heading",
           _near(ctl.command.heading_deg, 0.0, 0.01),
           f"{ctl.command.heading_deg:+.1f}")
    ctl.set_command({"mode": "crab", "heading_deg": 70.0, "speed": 0.0})
    _check("crab: a 70 deg demand is stored as 90",
           _near(ctl.command.heading_deg, 90.0, 0.01),
           f"{ctl.command.heading_deg:+.1f}")


def _test_one_shot_both_ways():
    """The one-shot setting has to be honoured in both directions.

    It used to be applied only on the way ON: `_ensure_one_shot` returned early
    when the config said off, the pre-flight only flagged "config wants it but
    the link lacks it", and the snapshot echoed the config rather than the
    link. Turning it off therefore did nothing, silently, while the GUI
    reported success.
    """
    from rover import preflight as pf

    c = RoverConfig().can

    # The pre-flight's own comparison, in both directions.
    for want, have, should_flag in [
            (True,  False, True),    # config on,  link off -> change it
            (False, True,  True),    # config off, link on  -> change it too
            (True,  True,  False),   # already agree
            (False, False, False)]:
        c.one_shot = want
        info = pf.LinkInfo(up=True, bitrate=int(c.bitrate), qlen=c.tx_queue_target,
                           one_shot=have)
        flagged = bool(c.one_shot) != bool(info.one_shot)
        _check(f"one-shot: config {'on' if want else 'off'} + link "
               f"{'on' if have else 'off'} -> "
               f"{'reconfigure' if should_flag else 'leave alone'}",
               flagged == should_flag)

    # The snapshot has to carry the link's real mode, not the config's wish.
    ctl = Controller(RoverConfig(), sim=True)
    ctl.cfg.can.one_shot = False
    ctl._link_one_shot = True          # what a link brought up elsewhere leaves
    snap = ctl.snapshot()
    _check("one-shot: snapshot reports the config's wish",
           snap["one_shot"] is False)
    _check("one-shot: snapshot also reports what the link actually has",
           snap["one_shot_link"] is True)
    _check("one-shot: a disagreement is visible to the GUI",
           snap["one_shot"] != snap["one_shot_link"])


def _test_shared_scale():
    """The command scale is one value shared by every input.

    It used to be two: a page variable in the browser and a field on RcMapper.
    They could not see each other, so the GUI and the handset drove at
    different speeds and the percentage on screen was only ever the browser's.
    """
    ctl = Controller(RoverConfig(), sim=True)
    mp = ctl.rc_map

    _check("scale: one value at start-up", ctl.scale == mp.scale, f"{ctl.scale}")

    ctl.set_scale(0.9)
    _check("scale: the handset sees what the GUI set", mp.scale == 0.9, f"{mp.scale}")

    mp._do("scale_down")
    _check("scale: the GUI sees what the handset set", ctl.scale == 0.8, f"{ctl.scale}")

    _check("scale: clamped at 100%", ctl.set_scale(5.0) == 1.0)
    _check("scale: clamped at 10%", ctl.set_scale(-1.0) == 0.1)
    _check("scale: nonsense leaves it alone", ctl.set_scale("abc") == 0.1)
    _check("scale: rounded to a whole 10%", ctl.set_scale(0.6666) == 0.7)

    # The handset drives from RcMapper, so the scale it applies must be the
    # shared one -- this is the arithmetic the speed mismatch came from.
    ctl.set_scale(0.5)
    ctl.cfg.motion.max_linear_speed_ms = 2.0
    ctl.cfg.safety.max_body_speed_ms = 10.0
    mp.update(_chans(ch3=2000), time.monotonic())
    _check("scale: the handset commands at the shared scale",
           _near(ctl.command.vx, 2.0 * 0.5, 0.02), f"vx={ctl.command.vx:.3f}")

    snap = ctl.snapshot()
    _check("scale: the snapshot carries it for the GUI", snap["scale"] == 0.5,
           str(snap.get("scale")))
    _check("scale: the rc block agrees with the top level",
           snap["rc"]["scale"] == snap["scale"])

    # Boost has to be reported from the command in force, not from whatever the
    # browser happens to be holding: on the handset it is a latching switch, so
    # it can be on with nobody touching the GUI at all.
    _check("boost: reported off when nothing asserts it", ctl.snapshot()["boost"] is False)
    ctl.set_command({"boost": True})
    _check("boost: reported on from the command in force",
           ctl.snapshot()["boost"] is True)


def _test_rc_set_home():
    """Set Home from the handset: bindable, fires only after the switch is
    HELD for SET_HOME_HOLD_S with the rover disabled (never on an edge - one
    glitchy frame re-zeroed the steering at a random angle), homes AND
    reconnects (pushing the driver parameters), and leaves the rover
    disabled. While enabled it refuses."""
    from .rc import SET_HOME_HOLD_S
    # A throwaway config file: connecting captures gains and autosaves, and
    # that must never land on the rover's real config.local.json.
    import tempfile
    tmp_cfg = os.path.join(tempfile.mkdtemp(prefix="rc_home_"), "cfg.json")
    ctl = Controller(RoverConfig(), sim=True, config_path=tmp_cfg)
    ctl.cfg.autosave = False
    ok, _ = ctl.connect()
    _check("rc home: sim connects", ok)
    time.sleep(0.3)
    ctl.cfg.bindings["rc_buttons"]["set_home"] = [rc_switch(8, 1600, 2200)]
    mp = ctl.rc_map
    mp.reset()
    mp.update(_chans(ch8=1000), 200.0)             # link up, switch low
    ctl.homed = False
    mp.update(_chans(ch8=2000), 200.02)            # a flick / one glitchy frame
    mp.update(_chans(ch8=1000), 200.04)
    time.sleep(0.5)
    _check("rc home: a flick (edge) does NOT home", not ctl.homed)

    pushes_before = sum(1 for e in ctl.log
                        if "parameters pushed" in e["msg"])
    t = 201.0
    mp.update(_chans(ch8=2000), t)                 # hold it...
    mp.update(_chans(ch8=2000), t + SET_HOME_HOLD_S / 2)
    _check("rc home: not yet, half way through the hold", not ctl.homed)
    mp.update(_chans(ch8=2000), t + SET_HOME_HOLD_S + 0.05)
    time.sleep(1.5)
    _check("rc home: held for the full hold, it homes a disabled rover", ctl.homed)
    pushes_after = sum(1 for e in ctl.log if "parameters pushed" in e["msg"])
    _check("rc home: it reconnects and pushes the parameters",
           ctl.connected and pushes_after >= pushes_before + 2,
           f"{pushes_before} -> {pushes_after} push messages")
    _check("rc home: the rover is left disabled", not ctl.enabled)
    mp.update(_chans(ch8=1000), t + SET_HOME_HOLD_S + 0.1)

    ctl.enable(True)
    _check("rc home: rover enables after homing", ctl.enabled)
    ctl.homed = False
    t = 210.0
    mp.update(_chans(ch8=2000), t)
    mp.update(_chans(ch8=2000), t + SET_HOME_HOLD_S + 0.05)
    time.sleep(1.0)
    _check("rc home: while ENABLED it refuses (no re-zero of a live rover)",
           not ctl.homed and ctl.enabled)
    ctl.enable(False)
    ctl.disconnect()


def _test_auto_start():
    """safety.auto_start: the first time every motor answers, connect -> set
    home -> enable, once, in that order -- and never by default, and never
    through a latched E-STOP."""
    import tempfile

    def rover(auto: bool):
        cfg = RoverConfig()
        cfg.safety.auto_start = auto
        cfg.safety.recovery_settle_s = 0.2
        tmp = os.path.join(tempfile.mkdtemp(prefix="auto_start_"), "cfg.json")
        c = Controller(cfg, sim=True, config_path=tmp)
        c.cfg.autosave = False
        return c

    def wait_for(pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred():
            time.sleep(0.05)
        return pred()

    ctl = rover(True)
    ctl.connect()
    _check("auto-start: enables the rover with nobody pressing anything",
           wait_for(lambda: ctl.enabled))
    _check("auto-start: it homed explicitly on the way", ctl.homed)
    msgs = [e["msg"] for e in ctl.log]
    begin = next((i for i, m in enumerate(msgs) if "all 8 motors answering" in m), -1)
    after = msgs[begin + 1:] if begin >= 0 else []

    def at(text):
        return next((i for i, m in enumerate(after) if text in m), -1)

    up, home, armed = at("CAN up"), at("homed FL/FR/RL/RR"), at("ENABLED")
    _check("auto-start: the order is connect -> set home -> enable",
           0 <= up < home < armed, f"connect@{up} home@{home} enable@{armed}")
    ctl.enable(False)
    time.sleep(1.0)
    starts = sum(1 for e in ctl.log if "all 8 motors answering" in e["msg"])
    _check("auto-start: runs once, not again while the motors stay up",
           starts == 1 and not ctl.enabled, f"{starts} runs")
    ctl.disconnect()

    ctl = rover(False)
    ctl.connect()
    time.sleep(1.2)
    _check("auto-start: off by default -- connecting does not enable or home",
           not ctl.enabled and not ctl.homed)
    ctl.disconnect()

    ctl = rover(True)
    ctl.trigger_estop("test")
    ctl.connect()
    wait_for(lambda: any("auto-start skipped" in e["msg"] for e in ctl.log), 3.0)
    _check("auto-start: a latched E-STOP stops it before anything happens",
           not ctl.enabled and not ctl.homed)
    ctl.disconnect()


def _test_auto_start():
    """safety.auto_start: the first time every motor answers, connect -> set
    home -> enable, once, in that order -- and never by default, and never
    through a latched E-STOP."""
    import tempfile

    def rover(auto: bool):
        cfg = RoverConfig()
        cfg.safety.auto_start = auto
        cfg.safety.recovery_settle_s = 0.2
        tmp = os.path.join(tempfile.mkdtemp(prefix="auto_start_"), "cfg.json")
        c = Controller(cfg, sim=True, config_path=tmp)
        c.cfg.autosave = False
        return c

    def wait_for(pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not pred():
            time.sleep(0.05)
        return pred()

    ctl = rover(True)
    ctl.connect()
    _check("auto-start: enables the rover with nobody pressing anything",
           wait_for(lambda: ctl.enabled))
    _check("auto-start: it homed explicitly on the way", ctl.homed)
    msgs = [e["msg"] for e in ctl.log]
    begin = next((i for i, m in enumerate(msgs) if "all 8 motors answering" in m), -1)
    after = msgs[begin + 1:] if begin >= 0 else []

    def at(text):
        return next((i for i, m in enumerate(after) if text in m), -1)

    up, home, armed = at("CAN up"), at("homed FL/FR/RL/RR"), at("ENABLED")
    _check("auto-start: the order is connect -> set home -> enable",
           0 <= up < home < armed, f"connect@{up} home@{home} enable@{armed}")
    ctl.enable(False)
    time.sleep(1.0)
    starts = sum(1 for e in ctl.log if "all 8 motors answering" in e["msg"])
    _check("auto-start: runs once, not again while the motors stay up",
           starts == 1 and not ctl.enabled, f"{starts} runs")
    ctl.disconnect()

    ctl = rover(False)
    ctl.connect()
    time.sleep(1.2)
    _check("auto-start: off by default -- connecting does not enable or home",
           not ctl.enabled and not ctl.homed)
    ctl.disconnect()

    ctl = rover(True)
    ctl.trigger_estop("test")
    ctl.connect()
    wait_for(lambda: any("auto-start skipped" in e["msg"] for e in ctl.log), 3.0)
    _check("auto-start: a latched E-STOP stops it before anything happens",
           not ctl.enabled and not ctl.homed)
    ctl.disconnect()


def self_test() -> int:
    print("--- kinematics ---")
    _test_kinematics()
    print("\n--- rover profile ---")
    _test_rover_profile()
    print("\n--- control law ---")
    _test_control_law()
    print("\n--- rc bindings ---")
    _test_rc_bindings()
    print("\n--- rc mapping ---")
    _test_rc_mapping()
    _test_rc_set_home()
    _test_auto_start()
    _test_shared_scale()
    _test_one_shot_both_ways()
    _test_crab_snapping()
    print("\n--- api + simulator ---")
    _test_api()
    print()
    if _FAILS:
        print(f"{len(_FAILS)} FAILED: {_FAILS}")
        return 1
    print("all checks passed")
    return 0