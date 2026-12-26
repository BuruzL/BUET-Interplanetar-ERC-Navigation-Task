"""Rover configuration: dataclasses, input-binding defaults, load/save of config.local.json."""
from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Tuple

from .protocol import (
    Protocol,
)

WHEELS: Tuple[str, ...] = ("FL", "FR", "RL", "RR")

# The project folder -- the one main.py and config.local.json live in, one
# level above this package. Everything that used to be "next to this file"
# is next to main.py now.
PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

CONFIG_PATH = os.path.join(PROJECT_DIR, "config.local.json")


# ============================================================================
#  CONFIG
# ============================================================================
# The whole rover, as data. Geometry, CAN ids, command codes, motor limits,
# tuning, the motion envelope, the safety chain and every input binding.
#
# All of it is live-editable from the GUI (PATCH /api/config) and persisted to
# config.local.json next to this file, so per-wheel trim, a re-numbered bus and
# a remapped gamepad all survive a restart. The motor driver itself only
# persists the home offset (0xB1); every other driver parameter is volatile and
# is re-pushed by this server on every connect.
#
# A patch is a partial tree -- {"steer": {"ids": {"FL": 11}}} is a legal body
# and touches nothing else.


def _per_wheel(value):
    """Default factory for a {FL,FR,RL,RR} -> value mapping."""
    return lambda: {w: value for w in WHEELS}


@dataclass
class Geometry:
    """Rover dimensions, in metres. These feed every mode's kinematics."""
    wheelbase_m: float = 0.60        # front axle to rear axle (rover length)
    track_m: float = 0.50            # left wheel to right wheel (rover width)
    wheel_radius_m: float = 0.11     # rolling radius

    # Per-wheel module positions, body frame: x forward, y left, metres.
    # Ignored unless use_module_positions is set, in which case they replace the
    # symmetric wheelbase/track layout entirely -- for a rover whose modules are
    # not on a rectangle, or whose base frame is not at the wheel centroid.
    use_module_positions: bool = False
    module_x: Dict[str, float] = field(default_factory=lambda: {
        "FL": 0.30, "FR": 0.30, "RL": -0.30, "RR": -0.30})
    module_y: Dict[str, float] = field(default_factory=lambda: {
        "FL": 0.25, "FR": -0.25, "RL": 0.25, "RR": -0.25})

    # Per-wheel rolling radius. 0 means "use wheel_radius_m". Set it when one
    # wheel is a different size, or to calibrate out tyre wear.
    wheel_radius_override: Dict[str, float] = field(default_factory=_per_wheel(0.0))

    # Horizontal offset from the steering axis to the wheel centre. Only used
    # for the scrub-torque estimate shown in the GUI; it does not enter the
    # kinematics.
    scrub_radius_m: float = 0.077

    # Ackermann: steer angle at full input, measured at the front axle
    # centreline, and how much the rear axle counter-steers.
    #   0 -> rotation centre on the rear axle, front wheels only steer
    #   1 -> rotation centre on the chassis midpoint, turning circle halves
    ackermann_max_steer_deg: float = 35.0
    ackermann_rear_ratio: float = 1.0

    # Spin about the wheel centroid rather than the body origin. Matters when
    # the module positions are asymmetric about the base frame.
    spin_about_centroid: bool = True


@dataclass
class MotorLimits:
    """Per-group driver parameters. 0 on a gain means 'leave the driver's own
    value alone' -- the server will not write it."""
    max_speed_rpm: float = 100.0
    max_iq_A: float = 5.0
    peak_iq_A: float = 20.0          # datasheet ceiling; max_iq_A is clamped to it
    accel_rpm_s: float = 200.0       # 0xB5, speed mode only
    pos_max_speed_rpm: float = 60.0  # 0xB2, position mode only
    iq_ramp_A_s: float = 0.0         # 0xB4, current mode only; 0 = don't write
    pos_kp: float = 0.0
    pos_ki: float = 0.0
    spd_kp: float = 0.0
    spd_ki: float = 0.0


@dataclass
class SteerConfig:
    """The four steering actuators, and the steering behaviour of a module."""
    # As wired on the rover -- FL and FR are the other way round from what the
    # numbering suggests, which is exactly the sort of thing that is easier to
    # record here than to remember.
    ids: Dict[str, int] = field(default_factory=lambda: {
        "FL": 6, "FR": 5, "RL": 7, "RR": 8})
    invert: Dict[str, bool] = field(default_factory=_per_wheel(False))
    # Software trim, degrees, added to every commanded angle. Takes out the
    # last degree or two of alignment error without re-homing.
    trim_deg: Dict[str, float] = field(default_factory=_per_wheel(0.0))

    # Mechanical travel. limit_deg is the symmetric range; min_deg/max_deg
    # narrow it per wheel when one module fouls something (0/0 = use limit_deg).
    limit_deg: float = 90.0
    min_deg: Dict[str, float] = field(default_factory=_per_wheel(0.0))
    max_deg: Dict[str, float] = field(default_factory=_per_wheel(0.0))

    # --- actuator model, ported from the reference controller ---------------
    # Top slew rate, and how hard the target may change speed. The target is
    # wound up to max_rate_deg_s and eased back down into the angle, which is
    # what stops the modules snapping. 720 deg/s^2 reaches full rate in ~1/3 s.
    max_rate_deg_s: float = 240.0
    accel_deg_s2: float = 720.0
    # Degrees of overlap past the travel limit before a module gives up its
    # current representation and flips to the mirrored one. Stops a direction
    # resting exactly on the limit from chattering.
    hysteresis_deg: float = 6.0
    # Allow "steer to the mirror and drive backwards". Turning this off forces
    # every direction to be reached by steering to it, which a +-90 module
    # simply cannot do for anything rearward.
    allow_mirror: bool = True

    # Counts reported/accepted by the angle commands per revolution of the
    # STEERING AXIS. If the driver reports motor-side turns rather than
    # output-side, set gear_ratio to the reduction (e.g. 36) -- confirm with the
    # per-wheel steer sweep on the Test bench before driving.
    counts_per_rev: int = 16384
    gear_ratio: float = 1.0
    model: str = "GIM6010-36"
    limits: MotorLimits = field(default_factory=lambda: MotorLimits(
        max_speed_rpm=100.0, max_iq_A=5.0, peak_iq_A=20.05,
        accel_rpm_s=400.0, pos_max_speed_rpm=60.0))


@dataclass
class DriveConfig:
    """The four drive actuators."""
    # As wired on the rover: the drive ids run the opposite way round the
    # chassis from the steering ids.
    ids: Dict[str, int] = field(default_factory=lambda: {
        "FL": 3, "FR": 4, "RL": 2, "RR": 1})
    # Mounting sign. False means positive rpm drives the wheel forward when the
    # module points straight ahead. On this rover it is the LEFT-hand wheels
    # that are mirrored, not the right -- measured, not assumed.
    invert: Dict[str, bool] = field(default_factory=lambda: {
        "FL": True, "FR": False, "RL": True, "RR": False})
    # Per-wheel scale on the commanded rpm, for matching mismatched actuators.
    speed_scale: Dict[str, float] = field(default_factory=_per_wheel(1.0))
    gear_ratio: float = 1.0          # extra reduction between output and wheel
    model: str = "GIM8108-9"
    # How the Brake control holds the rover:
    #   zero     command 0 rpm (the motor still freewheels on a slope)
    #   can_brake send the brake command (0xCE) -- a real holding brake
    #   disable  cut the motors entirely
    brake_mode: str = "zero"
    limits: MotorLimits = field(default_factory=lambda: MotorLimits(
        max_speed_rpm=200.0, max_iq_A=10.0, peak_iq_A=56.01,
        accel_rpm_s=100.0, pos_max_speed_rpm=100.0))


@dataclass
class Motion:
    """The motion envelope and the chassis-level smoothing, from the reference
    controller. Separate from Safety: these shape normal driving, Safety is the
    chain that stops it."""
    max_linear_speed_ms: float = 1.5     # forward/back ceiling
    max_strafe_speed_ms: float = 1.2     # sideways ceiling
    max_yaw_rate_rads: float = 1.5
    boost_multiplier: float = 2.0
    # What "slow" scales the command by while it is held -- the mirror of
    # boost, for threading the rover through something tight. Unlike boost it
    # only scales the command the GUI sends, never raises a ceiling, so it can
    # never make the rover go faster than it was already allowed to.
    slow_multiplier: float = 0.35
    # Seconds to ramp a chassis velocity axis from zero to full. 0 disables it.
    velocity_slew_time_s: float = 0.35
    # Below this commanded chassis speed the modules hold their last angle
    # instead of chasing the noise in atan2 of two near-zero numbers.
    steer_hold_threshold_ms: float = 0.02
    # Sweep the modules back to straight after this many idle seconds. 0 = off.
    # The sweep is rate limited like any other steer move, so the wheels turn
    # back at a believable speed rather than snapping.
    idle_center_delay_s: float = 0.6
    centered_tolerance_deg: float = 1.5
    # Ackermann steering self-centres at this rate, degrees per second, the
    # moment nothing is steering -- stick back to centre, key released, slider
    # let go. A real steering wheel comes back on its own and a rover with no
    # hand on it should be pointing straight, not holding the last corner it
    # was given. 0 keeps the old behaviour, where the angle simply stays put
    # until something else moves it.
    ackermann_return_deg_s: float = 180.0
    # Swerve turns as an arc, never on the spot: the yaw input is scaled by how
    # fast the rover is translating, so the rotation centre can never be closer
    # than this many metres and never falls inside the wheels. With no
    # translation the yaw input only aims the modules for the arc -- turning in
    # place is Spin mode's job. 0 = match Ackermann's tightest four-wheel-steer
    # turn.
    swerve_min_turn_radius_m: float = 0.0
    # Swerve yaw only works while the rover travels near forward or backward.
    # Yaw on top of a sideways strafe twists the modules into patterns nobody
    # can read, so the yaw input is honoured in full within this many degrees
    # of the fore-aft axis -- a band, not a line, because nobody can hold a
    # stick dead straight -- and fades to nothing across the next
    # swerve_yaw_fade_deg. 90 = yaw in every direction, the old behaviour.
    swerve_yaw_window_deg: float = 30.0
    swerve_yaw_fade_deg: float = 15.0
    # How drive speed is gated on the modules actually pointing where they were
    # told. cosine scales by cos(error) -- smooth, and what the reference
    # controller does. hard holds drive at zero until every module is within
    # safety.steer_ready_deg. both applies each. none disables the gate.
    align_gate: str = "both"
    # Crab headings are snapped to whole multiples of this many degrees, so the
    # rover translates along fixed axes instead of any diagonal you can hold a
    # stick at. 90 gives the four-way crab this rover wants -- straight ahead
    # and dead sideways, nothing in between -- because a crab that can sit at
    # 37 degrees is a crab whose heading nobody can reproduce or trim against.
    # 45 would add the diagonals; 0 restores the old continuous heading.
    crab_snap_deg: float = 90.0


@dataclass
class Safety:
    # If the browser stops sending drive commands for this long, drive speed is
    # zeroed. Steering angles are held (an angle is a position, not a velocity).
    watchdog_ms: int = 600
    # Hard alignment gate: drive is held at zero until the worst module is
    # within this of its target. See Motion.align_gate.
    steer_ready_deg: float = 8.0
    max_body_speed_ms: float = 1.5
    max_body_omega_rads: float = 1.5
    # Refuse to enable until the steering has been homed at least once.
    require_home: bool = True
    # The steering drivers keep their zero in flash, so a rover that was homed
    # last week is still homed after a reboot -- but `homed` is server-side
    # state that starts False every time this process starts, which is why a
    # fresh start used to refuse to arm with "steering not homed yet" until
    # someone pressed Set Home. Pressing Set Home to get past that is actively
    # harmful: it rewrites the zero to wherever the wheels happen to be
    # standing. With this on, a steering motor that is online and reporting a
    # position is taken at its word and counts as homed. Turn it off if your
    # drivers do not persist home across a power cycle.
    trust_driver_home: bool = True
    # If a commanded motor stops answering while the rover is enabled, disable
    # instead of carrying on. Driving three modules out of four is not a
    # manoeuvre anyone intends, and it stops the server hammering a dead node.
    disable_on_motor_loss: bool = True

    # --- automatic recovery after motors come back -----------------------
    # A kill switch that only cuts power to the motor drivers leaves this
    # server's own CAN interface up the whole time, so the bus connection
    # itself never drops and this server never automatically re-runs what
    # "Connect" does: clear faults, re-read the drivers, re-push every
    # volatile parameter (which is what restores a driver's PID gains after
    # they reset to a stiffer firmware default -- see capture_gains). Nothing
    # used to redo any of that on its own; pressing Connect by hand did,
    # which is why that always fixed it and simply waiting never did.
    #
    # The sequence, in order, and the order matters:
    #
    #   power cut  -> disable every motor immediately, and keep the disable
    #                 going out, so a driver that comes back up finds itself
    #                 switched off instead of live and holding
    #   power back -> disable, set home, connect, enable
    #
    # Home is taken while the motors are still free and sitting where the cut
    # left them; the reconnect after it is what re-pushes the gains that reset
    # on a cold boot.
    auto_recover: bool = True
    # Whether that recovery includes the Set Home step. On, because a zero
    # that is never re-taken is a zero that drifts a little further every
    # power cut. Note what Set Home means: it commits wherever the wheels are
    # sitting at that moment as the new zero, so it is only correct if they
    # come to rest straight. Turn it off if yours do not.
    auto_home_on_recover: bool = True
    # A pause after the last missing motor answers again before starting
    # recovery, so one reply is not mistaken for every motor being stable.
    recovery_settle_s: float = 0.5
    # First power-up: the first time every motor is answering after this
    # process starts -- at boot with the motors already on, or when they are
    # switched on later -- run connect, set home, enable, once, in that order.
    # Connect re-pushes the volatile driver parameters the motors booted
    # without; Set Home then commits wherever the wheels are sitting as the
    # new zero, so it is only right if they are parked straight. Waits
    # recovery_settle_s first, and never runs while E-STOP is latched.
    auto_start: bool = False
    # Latch an E-STOP automatically when a driver reports a fault, or when it
    # goes outside these bounds. 0 disables that check.
    estop_on_fault: bool = False
    temp_warn_C: int = 70
    temp_trip_C: int = 0
    voltage_min_V: float = 0.0
    voltage_max_V: float = 0.0


@dataclass
class CanConfig:
    """The bus itself, plus the loop rates."""
    channel: str = "can0"
    bitrate: int = 1_000_000
    control_hz: float = 50.0
    poll_hz: float = 5.0
    # Read command used by the telemetry poller: "status" (volt/temp/mode/fault),
    # "fast" (temp/Iq/speed/angle) or "angle".
    poll_command: str = "status"
    # Seconds without a reply before a motor is marked offline.
    offline_after_s: float = 1.0

    # --- transmit pacing ----------------------------------------------------
    # Every frame this server sends has to be ACKed by its motor. A motor that
    # is switched off ACKs nothing, and CAN retransmits an unacknowledged frame
    # forever, so the socket's transmit queue fills and writes start failing
    # with ENOBUFS ("No buffer space available", error 105). These settings keep
    # the bus quiet enough that a missing motor cannot flood it.
    #
    # A command that has not moved by more than its deadband is refreshed at
    # idle_refresh_hz rather than resent on every control tick.
    tx_deadband_deg: float = 0.05
    tx_deadband_rpm: float = 0.5
    idle_refresh_hz: float = 20.0
    # A motor that has stopped answering is probed at this rate instead of
    # being commanded at the full control rate.
    offline_probe_hz: float = 2.0
    # Rate at which the disable command is repeated while the rover is stopped.
    # It must keep going out so a motor powered up later is still caught, but
    # there is no reason to send it fifty times a second.
    disabled_refresh_hz: float = 5.0

    # --- transmit queue depth ------------------------------------------------
    # SocketCAN's own per-interface queue, independent of anything above. Below
    # tx_queue_warn_below the server flags it as the likely cause of ENOBUFS;
    # "Fix now" (or an automatic attempt on every connect) raises it to
    # tx_queue_target with one `ip link set <channel> txqueuelen`, live, no
    # link down/up needed.
    tx_queue_target: int = 1000
    tx_queue_warn_below: int = 100
    # Try the fix by itself every time the bus is opened, rather than waiting
    # for someone to notice the warning and press the button. Same command
    # either way; this just saves the click. Needs passwordless sudo for
    # `ip link`, same as CAN Up -- if that is not set up, the attempt fails
    # silently into a log line and the GUI button still works to surface it.
    auto_fix_tx_queue: bool = True

    # --- when a deeper queue is not enough -----------------------------------
    # Queue depth only buys time. The frames at the head of the queue are being
    # retransmitted forever because nothing ACKs them, so the queue never
    # drains and a 1000-deep queue fills just as surely as a 10-deep one -- it
    # simply takes longer. The three settings below attack the cause instead,
    # and are what to reach for when "Fix now" has already been pressed and
    # ENOBUFS is still coming.
    #
    # one_shot is the real cure: in one-shot mode the CAN controller makes a
    # single transmit attempt per frame and drops it if nobody ACKs, instead of
    # retrying to eternity. The queue then cannot back up no matter how many
    # motors are unpowered. The cost is that a frame lost to a genuine
    # collision is not retried either -- harmless here, because every command
    # this server sends is resent on the next control tick anyway. Changing it
    # is a ctrlmode change, so the link has to be cycled down/up to apply it.
    one_shot: bool = False
    # Treat a full queue as backpressure rather than an error: drop the frame,
    # keep driving, and log once in a while instead of one line per frame. The
    # old behaviour raised, which is what turned a quiet bus problem into a
    # screenful of red.
    tx_drop_on_full: bool = True
    # After a full queue, stop transmitting entirely for this long to let the
    # controller drain what it has. Without this the next control tick simply
    # refills the queue. 0 disables the pause.
    tx_backoff_ms: float = 200.0
    # Hard ceiling on frames per second across the whole bus, counting every
    # command and poll. 0 means no limit. Eight motors at 50 Hz is 400 fps,
    # which is ~5% of a 1 Mbit bus, so this is a backstop rather than a knob
    # that needs tuning -- set it if you want a guaranteed quiet bus.
    tx_max_fps: float = 0.0
    protocol: Protocol = field(default_factory=Protocol)

    # --- candump-format bus logging ------------------------------------------
    # Every frame this server sends or receives, written to a plain text file
    # in the same format `candump -L` uses, so a real-hardware problem this
    # server cannot fully explain from its own summary of events -- an
    # encoder drifting, a driver going quiet, a bus error -- has an actual
    # trace to look at, and can be replayed with candump/canplayer.
    log_enabled: bool = False
    # Directory the log files are written into, relative to this script
    # unless given as an absolute path. One file per "logging switched on",
    # named by when that happened; nothing is ever overwritten.
    log_dir: str = "can_logs"


# --- SIYI / MAVLink RC receiver --------------------------------------------
# A hand controller like the SIYI UniRC 7 Pro does not talk to this server at
# all: it talks to its ground unit, the air unit feeds the Pixhawk, and the
# Pixhawk republishes the stick positions as MAVLink RC_CHANNELS. So the rover
# reads the transmitter the same way it would read any other telemetry -- one
# thread on the autopilot link, pushing raw microseconds into the state
# snapshot, and the browser turns those into exactly the same actions a
# gamepad produces.
#
# Nothing here interprets a channel. Which channel is which stick, which way it
# points and which window of microseconds counts as "M3 is selected" all live
# in bindings.rc_axes / bindings.rc_buttons, editable in the GUI, because a
# transmitter's channel order is a property of how someone set the transmitter
# up, not of this rover.

DEFAULT_RC_PORT = (
    "/dev/serial/by-id/"
    "usb-Holybro_Pixhawk6C_2B0038001051333532333638-if00"
)


@dataclass
class RcConfig:
    """The MAVLink link the RC channels are read from."""
    # Off by default: a rover with no radio attached should not spend its life
    # retrying a serial port that is not there.
    enabled: bool = False
    port: str = DEFAULT_RC_PORT
    baud: int = 921600
    # If set, used instead of the serial port -- e.g. "udp:127.0.0.1:14550",
    # which is how you read the sticks while something else owns the USB link.
    udp: str = ""
    # Rate the autopilot is asked to stream RC_CHANNELS at.
    stream_hz: int = 50
    # RC older than this is not driving anything. The transmitter is not a
    # keyboard: nothing sends a "key up" when the link drops, so the only thing
    # that can tell a held stick from a dead radio is the age of the last
    # packet.
    stale_ms: int = 400
    # A channel reading below this is the receiver saying "no signal", not a
    # stick at the bottom of its travel.
    pwm_floor: int = 800


RC_CHANNELS = 16


# --- input bindings ---------------------------------------------------------
# Bindings are pure GUI state -- the server stores them so they persist, and
# hands them to the browser, which does the actual reading. Keeping them in the
# same config tree means a remapped gamepad is saved by the same Save button as
# everything else.
#
# An ACTION is a name the GUI knows how to perform. Hold actions are read every
# tick (drive_forward, boost, ...); press actions fire once on the edge
# (mode_swerve, estop, ...). Any action may have any number of keys bound to it,
# and a key may appear on more than one action.

HOLD_ACTIONS = (
    "drive_forward", "drive_back", "strafe_left", "strafe_right",
    "yaw_left", "yaw_right", "steer_left", "steer_right",
    "boost", "slow", "brake",
)

# "enable" and "disable" are the one-way pair next to "enable_toggle". A toggle
# is the wrong shape for a switch: a two-position toggle on the handset knows
# where it is, and entering its window should mean "be enabled", not "flip from
# whatever you were". With a toggle bound to a switch, an enable from the GUI
# leaves the switch lying about the state it is asserting.
PRESS_ACTIONS = (
    "stop", "estop", "clear_faults", "enable_toggle", "enable", "disable",
    "mode_swerve", "mode_ackermann", "mode_crab", "mode_spin",
    "mode_differential", "mode_manual", "mode_test",
    "mode_next", "mode_prev",
    "scale_up", "scale_down",
    "field_toggle", "recenter", "home_go",
    "wheel_next", "wheel_prev", "zero_angle",
    # Set Home (0xB1), the same as the GUI button: the wheels' current
    # position becomes 0 deg and is written to the drivers' flash. Unbound by
    # default everywhere -- pick the switch in Setup -> Controls.
    "set_home",
)

# Analogue inputs. A gamepad axis feeds one of these; the GUI turns them into
# the same command fields the keyboard hold actions do.
AXIS_ACTIONS = ("axis_forward", "axis_strafe", "axis_yaw", "axis_steer",
                "axis_throttle")


def default_axis(index: int = -1, invert: bool = False) -> dict:
    """index -1 means unbound. expo 0 is linear, 1 is fully cubic."""
    return {"index": index, "invert": invert, "deadzone": 0.12,
            "expo": 0.35, "scale": 1.0}


def default_rc_axis(channel: int = 0, invert: bool = False,
                    lo: int = 1000, mid: int = 1500, hi: int = 2000) -> dict:
    """One RC channel feeding one analogue action. Channel is 1-based; 0 is
    unbound.

    lo/mid/hi are that channel's own end points and centre in microseconds, so
    a transmitter whose stick sits at 1480 and only reaches 1920 still gives a
    full-scale, properly centred command. Each half is scaled separately
    against its own end point -- which is what stops an off-centre trim turning
    into a permanent lean on one side.

    The deadzone is smaller than the gamepad's: a physical gimbal with a
    centring spring is far steadier than a thumbstick, and 12% of a rover's
    speed range is a lot to throw away.
    """
    return {"channel": channel, "invert": invert, "deadzone": 0.05,
            "expo": 0.35, "scale": 1.0, "min": lo, "mid": mid, "max": hi}


def rc_switch(channel: int, lo: int, hi: int) -> dict:
    """A switch position: this action is live while channel reads [lo, hi).

    Windows rather than levels because that is what an RC switch actually is --
    a 6-position knob puts out six nominal pulse widths and lands near them,
    and a two-position toggle is simply a very wide window.
    """
    return {"channel": channel, "lo": lo, "hi": hi}


def _every_action(explicit: dict) -> dict:
    """Give every action a row, defaulting to unbound.

    A binding table is patched from the GUI one action at a time, and the
    config merge ignores a key that is not already in the tree -- so an action
    missing from this dict is an action that silently refuses to be bound, no
    matter what the GUI sends. Building the table from the action list rather
    than by hand means adding an action cannot reintroduce that.
    """
    out = {a: [] for a in HOLD_ACTIONS + PRESS_ACTIONS}
    out.update({k: list(v) for k, v in explicit.items()})
    return out


def default_bindings() -> dict:
    return {
        # Key names are lowercase KeyboardEvent.key values, so "w", "arrowup",
        # "shift", " " (space), "escape".
        "keyboard": _every_action({
            "drive_forward":    ["w", "arrowup"],
            "drive_back":       ["s", "arrowdown"],
            "strafe_left":      ["a", "arrowleft"],
            "strafe_right":     ["d", "arrowright"],
            "yaw_left":         ["q"],
            "yaw_right":        ["e"],
            "steer_left":       ["a", "arrowleft"],
            "steer_right":      ["d", "arrowright"],
            "boost":            ["shift"],
            "slow":             [],
            "brake":            [" "],
            "stop":             ["c"],
            "estop":            ["x"],
            "clear_faults":     ["f"],
            "enable_toggle":    ["enter"],
            "mode_swerve":      ["1"],
            "mode_ackermann":   ["2"],
            "mode_crab":        ["3"],
            "mode_spin":        ["4"],
            "mode_differential": ["5"],
            "mode_manual":      ["6"],
            "mode_test":        ["7"],
            "mode_next":        ["tab"],
            "mode_prev":        [],
            "scale_up":         ["="],
            "scale_down":       ["-"],
            "field_toggle":     ["v"],
            "recenter":         ["r"],
            "home_go":          ["h"],
            "wheel_next":       ["]"],
            "wheel_prev":       ["["],
            "zero_angle":       ["z"],
        }),
        "gamepad_enabled": True,
        # -1 picks the first connected pad; otherwise the navigator index.
        "gamepad_index": -1,
        # Indices below are the W3C "standard" gamepad mapping, which is what a
        # wired Xbox-layout pad reports. Use the tester in the GUI to find the
        # numbers for anything else -- press a control and it tells you.
        "axes": {
            # Stick up is -1, so forward is inverted. Stick left is -1 and the
            # body frame has +y to the left, so strafe is inverted too.
            "axis_forward":  default_axis(1, True),
            "axis_strafe":   default_axis(0, True),
            "axis_yaw":      default_axis(2, True),
            "axis_steer":    default_axis(0, True),
            "axis_throttle": default_axis(-1, False),
        },
        "buttons": _every_action({
            "boost":            [7],     # right trigger
            "brake":            [0],     # A / cross
            "stop":             [8],     # back / select
            "estop":            [1],     # B / circle
            "clear_faults":     [6],     # left trigger
            "enable_toggle":    [9],     # start
            "mode_swerve":      [],
            "mode_ackermann":   [],
            "mode_crab":        [],
            "mode_spin":        [],
            "mode_differential": [],
            "mode_manual":      [],
            "mode_test":        [],
            "mode_next":        [15],    # dpad right
            "mode_prev":        [14],    # dpad left
            "scale_up":         [12],    # dpad up
            "scale_down":       [13],    # dpad down
            "field_toggle":     [3],     # Y / triangle
            "recenter":         [2],     # X / square
            "home_go":          [],
            "wheel_next":       [5],     # right bumper
            "wheel_prev":       [4],     # left bumper
        }),

        # ---- SIYI UniRC 7 Pro (or any MAVLink RC) --------------------------
        # Defaults match the handset as it is set up on this rover, and are
        # laid out so the two gimbals land on the same actions the two sticks
        # of a gamepad do:
        #
        #   CH3 = left  stick Y  -> forward / back     (gamepad left stick Y)
        #   CH4 = left  stick X  -> strafe / steer     (gamepad left stick X)
        #   CH1 = right stick X  -> yaw                (gamepad right stick X)
        #   CH2 = right stick Y  -> free (throttle, unbound)
        #   CH5 = M1..M6         -> drive modes        (one 6-position channel)
        #   CH9 / CH10           -> boost / slow
        #
        # Invert follows the gamepad's reasoning, not the radio's: a stick
        # pushed right reads high on RC and +1 on a pad alike, and the body
        # frame has +y to the left, so strafe and yaw are inverted in both.
        # Forward is NOT inverted here, because a pad reports stick-up as -1
        # and a radio reports it as a high pulse.
        "rc_enabled": True,
        "rc_axes": {
            "axis_forward":  default_rc_axis(3, False),
            "axis_strafe":   default_rc_axis(4, True),
            "axis_yaw":      default_rc_axis(1, True),
            "axis_steer":    default_rc_axis(4, True),
            # CH2 (right stick Y) is free -- bind it here if you want a second
            # throttle rather than leaving the right stick's other half idle.
            "axis_throttle": default_rc_axis(0, False),
        },
        # M1..M6 arrive as one channel at six pulse widths, 1000 to 2000 in
        # 200 us steps, so each mode gets the 200 us window centred on its
        # step. A window is entered once, which is the edge the mode change
        # fires on, and nothing fires while the knob sits still.
        "rc_buttons": _every_action({
            "boost":            [rc_switch(9, 1600, 2200)],
            "slow":             [rc_switch(10, 1600, 2200)],
            "brake":            [],
            "stop":             [],
            "estop":            [],
            "clear_faults":     [],
            "enable_toggle":    [],
            "mode_swerve":      [rc_switch(5, 900, 1100)],    # M1
            "mode_ackermann":   [rc_switch(5, 1100, 1300)],   # M2
            "mode_crab":        [rc_switch(5, 1300, 1500)],   # M3
            "mode_spin":        [rc_switch(5, 1500, 1700)],   # M4
            "mode_differential": [rc_switch(5, 1700, 1900)],  # M5
            "mode_manual":      [rc_switch(5, 1900, 2100)],   # M6
        }),
    }


@dataclass
class RoverConfig:
    # Write every change straight back to config.local.json. On by default:
    # a rover's CAN ids and trim are not something anyone wants to re-enter
    # because they forgot to press a button.
    autosave: bool = True
    geometry: Geometry = field(default_factory=Geometry)
    steer: SteerConfig = field(default_factory=SteerConfig)
    drive: DriveConfig = field(default_factory=DriveConfig)
    motion: Motion = field(default_factory=Motion)
    safety: Safety = field(default_factory=Safety)
    can: CanConfig = field(default_factory=CanConfig)
    rc: RcConfig = field(default_factory=RcConfig)
    bindings: dict = field(default_factory=default_bindings)

    # ---- persistence ------------------------------------------------------
    def to_dict(self) -> dict:
        return asdict(self)

    def save(self, path: str = CONFIG_PATH) -> str:
        tmp = f"{path}.tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2, sort_keys=False)
        os.replace(tmp, path)
        return path

    @classmethod
    def load(cls, path: str = CONFIG_PATH) -> "RoverConfig":
        cfg = cls()
        if os.path.exists(path):
            try:
                with open(path, encoding="utf-8") as f:
                    cfg.apply(json.load(f))
            except Exception as e:  # noqa: BLE001 - a bad file must not stop boot
                print(f"[warn ] {os.path.basename(path)} ignored: {e}", flush=True)
        cfg.adopt_new_bindings()
        return cfg

    def adopt_new_bindings(self) -> List[str]:
        """Give an action that has never had a button the default it now has.

        A config saved before an action existed carries it as an empty list,
        and an empty list is indistinguishable from "leave it alone" -- so a
        button added later would simply never appear on anyone's rover who had
        already saved a config. Only genuinely empty bindings are filled, and
        what was filled is returned so it can be said out loud rather than
        changing under someone silently.
        """
        defaults = default_bindings()
        filled = []
        for kind in ("buttons", "keyboard", "rc_buttons"):
            mine = (self.bindings or {}).get(kind) or {}
            for action, default in (defaults.get(kind) or {}).items():
                if default and not mine.get(action):
                    mine[action] = list(default)
                    filled.append(f"{action}={default}")
        return filled

    def apply(self, patch: dict) -> None:
        """Deep-merge a partial config tree (what the GUI PATCHes) into this."""
        _merge(self, patch or {})

    # ---- derived geometry -------------------------------------------------
    def wheel_positions(self) -> Dict[str, Tuple[float, float]]:
        """Module positions in the body frame: x forward, y left, metres."""
        g = self.geometry
        if g.use_module_positions:
            return {w: (float(g.module_x.get(w, 0.0)),
                        float(g.module_y.get(w, 0.0))) for w in WHEELS}
        L, W = g.wheelbase_m, g.track_m
        return {"FL": (+L / 2, +W / 2), "FR": (+L / 2, -W / 2),
                "RL": (-L / 2, +W / 2), "RR": (-L / 2, -W / 2)}

    def wheel_radius(self, wheel: str) -> float:
        r = float(self.geometry.wheel_radius_override.get(wheel, 0.0) or 0.0)
        return r if r > 1e-6 else float(self.geometry.wheel_radius_m)

    def steer_range(self, wheel: str) -> Tuple[float, float]:
        """Travel limits for one module, degrees. Falls back to +-limit_deg."""
        s = self.steer
        lim = abs(float(s.limit_deg))
        lo = float(s.min_deg.get(wheel, 0.0) or 0.0)
        hi = float(s.max_deg.get(wheel, 0.0) or 0.0)
        if lo == 0.0 and hi == 0.0:
            return -lim, lim
        return max(-lim, min(lo, hi)), min(lim, max(lo, hi))


def _merge(obj, patch: dict) -> None:
    """Merge a JSON patch into a dataclass tree or a plain dict, in place.

    Nested dataclasses recurse. Plain dicts deep-merge key by key, so a patch
    of {"bindings": {"keyboard": {"boost": ["alt"]}}} rebinds boost and leaves
    every other key alone. Lists replace wholesale -- a binding list has no
    meaningful element identity.
    """
    for key, val in (patch or {}).items():
        if isinstance(obj, dict):
            cur = obj.get(key)
            has = key in obj
        else:
            cur = getattr(obj, key, None)
            has = hasattr(obj, key)
        if not has:
            continue

        if hasattr(cur, "__dataclass_fields__") and isinstance(val, dict):
            _merge(cur, val)
            continue
        if isinstance(cur, dict) and isinstance(val, dict):
            _merge(cur, val)
            continue

        new = val
        if cur is not None and not isinstance(cur, (list, dict)) \
                and not isinstance(val, (list, dict)):
            try:
                new = type(cur)(val)
            except (TypeError, ValueError):
                new = val
        if isinstance(obj, dict):
            obj[key] = new
        else:
            setattr(obj, key, new)