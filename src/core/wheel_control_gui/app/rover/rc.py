"""SIYI / MAVLink RC input: the Pixhawk reader thread and the channel-to-command mapper."""
from __future__ import annotations

import math
import threading
import time
from typing import TYPE_CHECKING, Dict, List, Optional

from .config import (
    PRESS_ACTIONS,
    RC_CHANNELS,
    RcConfig,
    WHEELS,
)

if TYPE_CHECKING:            # annotation only -- no import cycle
    from .controller import Controller

from .kinematics import (
    _clamp,
)
from .state import (
    CYCLE_MODES,
    VALID_MODES,
)

# RC Set Home fires only after its switch is held this long, rover disabled.
SET_HOME_HOLD_S = 2.0

def _rc_hint(err: str) -> str:
    """One line of what to do about the usual RC link failures."""
    e = err.lower()
    if "no module named 'serial'" in e:
        return " -- pip install pyserial"
    if "permission denied" in e:
        return (" -- your user cannot open the Pixhawk port: "
                "sudo usermod -aG dialout $USER, then log out and back in")
    if "no such file" in e or "could not open port" in e:
        return " -- Pixhawk not plugged in, or a different port (--rc-port)"
    if "heartbeat" in e:
        return (" -- port opens but no MAVLink: try the other interface "
                "(...-if02) with --rc-port, or check nothing else holds it")
    if "busy" in e or "multiple access" in e:
        return (" -- another program holds the port (Mission Planner, QGC, "
                "MAVProxy, ModemManager)")
    return ""


class RcLink:
    """Reads RC_CHANNELS off a MAVLink autopilot in a background thread.

    Deliberately dumb: it publishes raw microseconds and how old they are, and
    nothing else. Every decision about what a channel means is made in the
    browser against the bindings, so the SIYI handset goes through exactly the
    same action table the keyboard and the gamepad do -- one place where
    "forward" is defined, not three.

    The thread reconnects on its own forever. A transmitter that gets switched
    off mid-drive, or a USB cable that gets knocked, has to come back without
    anyone pressing anything, and until it does the age in the snapshot goes
    stale and the browser stops letting RC drive.
    """

    def __init__(self, emit, on_frame=None):
        self._emit = emit
        # Called with (channels, monotonic) on the thread that read the frame,
        # the instant it lands. This is the whole point of reading RC here
        # rather than in the browser, so it must not be deferred to a queue or
        # a poll: the command has to be in place before the next control step.
        self._on_frame = on_frame
        self._lock = threading.Lock()
        self._chan: List[Optional[int]] = [None] * RC_CHANNELS
        self._last_rx = 0.0          # monotonic; 0 = nothing ever received
        self._state = "off"
        self._msg = "RC input disabled"
        self._health: Optional[bool] = None
        self._packets = 0
        self._hz = 0.0
        self._hz_n = 0
        self._hz_at = time.monotonic()
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._key: Optional[tuple] = None    # the settings the thread is running

    # ---------------------------------------------------------- lifecycle --
    @staticmethod
    def _settings(rc: RcConfig) -> tuple:
        return (bool(rc.enabled), (rc.udp or "").strip(), rc.port,
                int(rc.baud), int(rc.stream_hz))

    def configure(self, rc: RcConfig, force: bool = False):
        """Start, stop or restart the reader to match the config.

        A no-op when nothing that matters changed, so the config autosave
        firing on every slider drag does not tear down the radio link.
        """
        key = self._settings(rc)
        if key == self._key and not force and (
                self._thread is None or self._thread.is_alive()):
            return
        self.stop()
        self._key = key
        if not rc.enabled:
            self._set_link("off", "RC input disabled")
            return
        source = (rc.udp or "").strip() or rc.port
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._run, args=(source, int(rc.baud), int(rc.stream_hz),
                                    self._stop),
            name="rc-link", daemon=True)
        self._thread.start()
        self._emit("info", f"RC input reading {source}")

    def stop(self):
        if self._thread is not None:
            self._stop.set()
            self._thread.join(timeout=2.0)
            self._thread = None
        with self._lock:
            self._chan = [None] * RC_CHANNELS
            self._last_rx = 0.0

    # -------------------------------------------------------------- state --
    def _set_link(self, state: str, msg: str):
        with self._lock:
            self._state, self._msg = state, msg

    def _push(self, values) -> None:
        # 65535 is MAVLink for "this channel is not in use".
        chans = [None if (v is None or v == 65535) else int(v) for v in values]
        chans += [None] * (RC_CHANNELS - len(chans))
        chans = chans[:RC_CHANNELS]
        now = time.monotonic()
        with self._lock:
            self._chan = chans
            self._last_rx = now
            self._packets += 1
            self._hz_n += 1
            # Rate is counted here, not in snapshot(): computing it where it is
            # read made the number depend on how often someone happened to ask,
            # which is exactly backwards for a diagnostic whose whole job is to
            # tell you the autopilot is streaming too slowly.
            if now - self._hz_at >= 1.0:
                self._hz = self._hz_n / (now - self._hz_at)
                self._hz_n, self._hz_at = 0, now
        if self._on_frame is not None:
            try:
                self._on_frame(chans, now)
            except Exception as e:  # noqa: BLE001 - never kill the reader
                self._emit("error", f"RC mapping: {e}")

    def fresh(self, stale_ms: float) -> bool:
        """Whether the last frame is recent enough to drive anything.

        A transmitter that goes away does not send a "sticks centred" message
        on its way out -- the last thing it said was whatever it was doing,
        and holding that is a rover that keeps going after the radio dies. The
        age of the last packet is the only thing that tells the two apart.
        """
        with self._lock:
            if self._last_rx == 0.0 or self._state != "connected":
                return False
            return (time.monotonic() - self._last_rx) <= stale_ms / 1000.0

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            # A link that stopped delivering has to show a falling rate rather
            # than the last healthy number frozen in place.
            if now - self._hz_at >= 2.0:
                self._hz = self._hz_n / (now - self._hz_at)
                self._hz_n, self._hz_at = 0, now
            age = None if self._last_rx == 0.0 else now - self._last_rx
            return {
                "state": self._state, "msg": self._msg,
                "channels": list(self._chan),
                "age": None if age is None else round(age, 3),
                "hz": round(self._hz, 1),
                "health": self._health,
                "packets": self._packets,
            }

    # --------------------------------------------------------------- read --
    def _run(self, source: str, baud: int, stream_hz: int,
             stop: threading.Event):
        try:
            from pymavlink import mavutil
        except ImportError:
            self._set_link("error", "pymavlink is not installed "
                                    "(pip install pymavlink)")
            self._emit("error", "RC input needs pymavlink: pip install pymavlink")
            return

        said = ""
        # Last error printed to the console. The link retries every 3 s, so
        # each distinct failure is said ONCE -- enough to see "Permission
        # denied" in the terminal without it scrolling everything else away.
        told = ""
        while not stop.is_set():
            master = None
            try:
                self._set_link("connecting", f"opening {source}")
                # source_system 255 so the autopilot sees a ground station and
                # not a second copy of itself.
                master = mavutil.mavlink_connection(source, baud=baud,
                                                    source_system=255)
                self._set_link("connecting", "waiting for a heartbeat")
                if master.wait_heartbeat(timeout=10) is None:
                    raise TimeoutError("no heartbeat within 10 s")

                ident = f"sys {master.target_system}/{master.target_component}"

                def request():
                    interval_us = int(1e6 / max(1, stream_hz))
                    for msg_id in (65, 35):   # RC_CHANNELS, RC_CHANNELS_RAW
                        master.mav.command_long_send(
                            master.target_system, master.target_component,
                            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                            0, msg_id, interval_us, 0, 0, 0, 0, 0)
                    # Older firmware ignores SET_MESSAGE_INTERVAL; ask the
                    # legacy way as well rather than sitting there silent.
                    master.mav.request_data_stream_send(
                        master.target_system, master.target_component,
                        mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS,
                        stream_hz, 1)
                    master.mav.request_data_stream_send(
                        master.target_system, master.target_component,
                        mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2, 1)

                request()
                self._set_link("connected", ident)
                if said != ident:
                    self._emit("info", f"RC input connected -- {ident}")
                    said = ident
                told = ""
                last_hb = last_req = time.monotonic()

                while not stop.is_set():
                    msg = master.recv_match(
                        type=["HEARTBEAT", "SYS_STATUS",
                              "RC_CHANNELS", "RC_CHANNELS_RAW"],
                        blocking=True, timeout=1)
                    now = time.monotonic()
                    # Re-ask periodically: a Pixhawk that reboots comes back
                    # streaming whatever its parameters say, not what we asked
                    # for before it went down.
                    if now - last_req > 5:
                        request()
                        last_req = now
                    if msg is None:
                        if now - last_hb > 5:
                            self._set_link("timeout", "no heartbeat for 5 s")
                        continue

                    kind = msg.get_type()
                    if kind == "HEARTBEAT":
                        last_hb = now
                        self._set_link("connected", ident)
                    elif kind == "SYS_STATUS":
                        # bit 16 = MAV_SYS_STATUS_SENSOR_RC_RECEIVER
                        with self._lock:
                            self._health = bool(
                                msg.onboard_control_sensors_health & 0x10000)
                    elif kind == "RC_CHANNELS":
                        self._push([getattr(msg, f"chan{i}_raw", 65535)
                                    for i in range(1, 17)])
                    elif kind == "RC_CHANNELS_RAW":
                        self._push([getattr(msg, f"chan{i}_raw", 65535)
                                    for i in range(1, 9)])

            except Exception as e:  # noqa: BLE001 - the link must keep retrying
                err = f"{type(e).__name__}: {e}"
                self._set_link("error", err)
                said = ""
                if err != told:
                    told = err
                    self._emit("warn", f"RC link: {err}{_rc_hint(err)} "
                                       "(retrying every 3 s)")
            finally:
                try:
                    if master is not None:
                        master.close()
                except Exception:  # noqa: BLE001
                    pass
            # Wait between attempts, but wake immediately on stop so a config
            # change does not sit here for three seconds.
            if not stop.is_set():
                stop.wait(3.0)


# Degrees per second a held steering input walks an angle. Shared with the
# browser, which jogs the same angles from the keyboard at the same rate.
RC_ANGLE_RATE_DEG_S = 90.0


class RcMapper:
    """Turns RC channels into a rover command, here, on the rover.

    This used to live in the browser, next to the keyboard and gamepad
    handling, which read nicely and drove badly: the stick positions arrive on
    the Jetson from the Pixhawk, and going out to a browser and back before
    anything moved cost a measured 76 ms on localhost -- 26 ms waiting for the
    next state push, then 50 ms of the browser sitting on the value until its
    own 20 Hz tick -- before the radio link, the control loop or any WiFi
    between the Jetson and whoever is holding the laptop. A gamepad never had
    that, because it is read in the same tick that sends the command, which is
    exactly why the pad felt fine and the handset felt like driving through
    treacle.

    So the mapping happens on the frame that carries it: RcLink calls update()
    the instant a packet lands, and the command is in place before the next
    control step. Nothing about the *bindings* moved -- they are still the
    ones edited in the GUI and saved in config.local.json, still the same
    action names the keyboard and pad use. Only the arithmetic moved, and it
    now exists in one place instead of two.
    """

    def __init__(self, ctl: "Controller"):
        self.ctl = ctl
        self.steer_deg = 0.0        # ackermann steering-wheel position
        self.heading_deg = 0.0      # crab heading
        self._mode_seen: Optional[str] = None
        self.manual_wheel = 0
        self.boost = False
        self.slow = False
        self.brake = False
        self._active: Dict[str, bool] = {}
        self._armed = False         # see update(): an edge needs a "before"
        # Set Home re-zeroes all four steering motors at their CURRENT angles,
        # so it is never an edge: the switch must sit in its window for
        # SET_HOME_HOLD_S, continuously, with the rover disabled. One glitchy
        # frame or a failsafe value crossing the window used to fire it.
        self._set_home_since: Optional[float] = None
        self._set_home_fired = False
        self._homing = False        # a Set Home + Connect is in progress
        self._last: Optional[float] = None

    # The command scale is not ours: it lives on the Controller so the GUI,
    # the keyboard, the pad and the handset all read and write one number.
    # Kept as a property so every `self.scale` below still reads naturally.
    @property
    def scale(self) -> float:
        return self.ctl.scale

    @scale.setter
    def scale(self, v: float) -> None:
        self.ctl.set_scale(v)

    # ------------------------------------------------------------- reading --
    def _bindings(self) -> dict:
        return self.ctl.cfg.bindings or {}

    def _raw(self, chans: List[Optional[int]], channel) -> Optional[int]:
        """Microseconds on a 1-based channel, or None for unbound / not
        reported / below the floor, which is the receiver saying "no signal"
        rather than a stick at the bottom of its travel."""
        try:
            ch = int(channel)
        except (TypeError, ValueError):
            return None
        if ch < 1 or ch > len(chans):
            return None
        v = chans[ch - 1]
        if v is None or v < self.ctl.cfg.rc.pwm_floor:
            return None
        return v

    def axis(self, chans: List[Optional[int]], name: str) -> float:
        """One channel to -1..+1.

        Each half is scaled against its own end point, so a centre that does
        not sit exactly halfway between the ends still gives full travel both
        ways rather than a permanent lean to one side.
        """
        spec = (self._bindings().get("rc_axes") or {}).get(name)
        if not spec:
            return 0.0
        raw = self._raw(chans, spec.get("channel", 0))
        if raw is None:
            return 0.0
        mid = float(spec.get("mid", 1500) or 1500)
        span = (float(spec.get("max", 2000)) - mid if raw >= mid
                else mid - float(spec.get("min", 1000)))
        v = _clamp((raw - mid) / span, -1.0, 1.0) if span > 1 else 0.0
        if spec.get("invert"):
            v = -v
        dz = float(spec.get("deadzone", 0.0) or 0.0)
        if abs(v) <= dz:
            return 0.0
        v = ((abs(v) - dz) / (1.0 - dz)) * (1.0 if v > 0 else -1.0)
        e = _clamp(float(spec.get("expo", 0.0) or 0.0), 0.0, 1.0)
        v = (1 - e) * v + e * v ** 3
        return _clamp(v * float(spec.get("scale", 1.0) or 1.0), -1.0, 1.0)

    def _switch_on(self, chans, trig: dict) -> bool:
        """A switch position is live while its channel sits in [lo, hi).
        Half-open, so the six windows of an M1-M6 knob can be written back to
        back without two of them claiming the same microsecond."""
        raw = self._raw(chans, trig.get("channel", 0))
        return raw is not None and trig.get("lo", 0) <= raw < trig.get("hi", 0)

    def held(self, chans, action: str) -> bool:
        return any(self._switch_on(chans, t)
                   for t in ((self._bindings().get("rc_buttons") or {})
                             .get(action) or []))

    # -------------------------------------------------------------- driving --
    def reset(self):
        """Forget everything positional. Called when RC stops being in control,
        so picking the handset back up does not resume a half-turned wheel."""
        self._active = {}
        self._armed = False
        self._last = None
        self.boost = self.slow = self.brake = False

    def update(self, chans: List[Optional[int]], now: float) -> None:
        """One RC frame: fire any switch edges, then command the rover."""
        dt = 0.02 if self._last is None else _clamp(now - self._last, 1e-4, 0.25)
        self._last = now

        # --- switch edges -------------------------------------------------
        nxt = {a: self.held(chans, a) for a in PRESS_ACTIONS}
        if self._armed:
            for action, on in nxt.items():
                if action == "set_home":
                    continue                        # hold, not edge: below
                if on and not self._active.get(action):
                    self._do(action)
        self._update_set_home_hold(self._armed and nxt.get("set_home", False), now)
        # The first frame after the link comes up only records where the
        # switches are. Coming back from a dropout with the mode knob already
        # on M4 is not someone selecting M4, and must never be someone
        # selecting e-stop.
        self._active = nxt
        self._armed = True

        # --- hold actions -------------------------------------------------
        self.boost = self.held(chans, "boost")
        # Slow only ever shrinks the command; it never lifts a ceiling, so it
        # cannot become a way of going faster. Boost wins if both are held.
        self.slow = self.held(chans, "slow") and not self.boost
        self.brake = self.held(chans, "brake")

        m, ctl = self.ctl.cfg.motion, self.ctl
        sc = self.scale * (m.slow_multiplier if self.slow else 1.0)
        boost = m.boost_multiplier if self.boost else 1.0
        v_max = m.max_linear_speed_ms * sc * boost
        vy_max = m.max_strafe_speed_ms * sc * boost
        w_max = m.max_yaw_rate_rads * sc

        fwd = self.axis(chans, "axis_forward")
        thr = self.axis(chans, "axis_throttle")
        if abs(thr) > abs(fwd):
            fwd = thr
        side = self.axis(chans, "axis_strafe")
        yaw = self.axis(chans, "axis_yaw")
        steer_abs = self.axis(chans, "axis_steer")

        mode = ctl.command.mode
        if mode != self._mode_seen:
            # The mode changed, here or under the handset (GUI, API): start
            # from the heading the controller gave it -- crab enters sideways.
            self._mode_seen = mode
            if mode == "crab":
                self.heading_deg = ctl.command.heading_deg
        cmd: dict = {"boost": self.boost, "brake": self.brake}

        if mode == "swerve":
            cmd.update(vx=fwd * v_max, vy=side * vy_max, omega=yaw * w_max)
        elif mode == "spin":
            # Either the dedicated rotate axis or a sideways push spins it.
            cmd.update(omega=(yaw if abs(yaw) > 0.01 else side) * w_max)
        elif mode == "differential":
            cmd.update(vx=fwd * v_max,
                       omega=(yaw if abs(yaw) > 0.01 else side) * w_max)
        elif mode == "ackermann":
            cap = min(ctl.cfg.steer.limit_deg,
                      ctl.cfg.geometry.ackermann_max_steer_deg)
            if abs(steer_abs) > 0.02:
                # The stick IS the steering wheel, centre included -- which is
                # what makes letting go of it come back to straight.
                self.steer_deg = _clamp(steer_abs * cap, -cap, cap)
            else:
                back = float(m.ackermann_return_deg_s or 0.0) * dt
                if back > 0 and self.steer_deg != 0.0:
                    self.steer_deg = (0.0 if abs(self.steer_deg) <= back
                                      else self.steer_deg
                                      - math.copysign(back, self.steer_deg))
            cmd.update(speed=fwd * v_max, steer_deg=self.steer_deg)
        elif mode == "crab":
            lim = ctl.cfg.steer.limit_deg
            if abs(steer_abs) > 0.02:
                self.heading_deg = _clamp(steer_abs * lim, -lim, lim)
            cmd.update(speed=fwd * v_max, heading_deg=self.heading_deg)
        elif mode == "manual":
            wheel = WHEELS[self.manual_wheel % len(WHEELS)]
            d = side if abs(side) > 0.02 else 0.0
            if d:
                lo, hi = ctl.cfg.steer_range(wheel)
                ctl.set_manual_steer(
                    wheel,
                    _clamp(ctl.manual_steer[wheel]
                           + d * RC_ANGLE_RATE_DEG_S * dt, lo, hi))
            # Still command, with the drive held at zero: manual jogs an angle,
            # but the watchdog is fed by the command stamp, and a centred stick
            # would otherwise let it trip mid-jog.
            cmd.update(vx=0.0, vy=0.0, omega=0.0, speed=0.0)
        else:
            # The test bench is a GUI view, not something to drive blind from
            # a handset: leave it alone entirely.
            return

        ctl.set_command(cmd, source="rc")

    # -------------------------------------------------------------- actions --
    def _do(self, action: str):
        ctl = self.ctl
        if action == "stop":
            ctl.set_command({"vx": 0, "vy": 0, "omega": 0, "speed": 0,
                             "boost": False, "brake": False}, source="rc")
            self.steer_deg = self.heading_deg = 0.0
        elif action == "estop":
            if ctl.estop:
                ctl.clear_estop()
            else:
                ctl.trigger_estop("RC switch")
        elif action == "clear_faults":
            threading.Thread(target=ctl.clear_faults, daemon=True).start()
        elif action in ("enable_toggle", "enable", "disable"):
            want = (not ctl.enabled if action == "enable_toggle"
                    else action == "enable")
            threading.Thread(target=ctl.enable, args=(want,), daemon=True).start()
        elif action == "recenter":
            self.steer_deg = self.heading_deg = 0.0
            ctl.recenter()
        elif action == "home_go":
            threading.Thread(target=ctl.go_home, daemon=True).start()
        elif action == "set_home":
            # The handset has no Connect button, so its Set Home is the GUI's
            # two steps in one press: Set Home, then Connect. See
            # _home_and_connect. Enable / disable stay separate actions.
            if self._homing:
                ctl.emit("info", "RC Set Home: already running")
            else:
                self._homing = True
                threading.Thread(target=self._home_and_connect,
                                 name="rc-home", daemon=True).start()
        elif action in ("scale_up", "scale_down"):
            step = 0.1 if action == "scale_up" else -0.1
            ctl.set_scale(self.scale + step)
            ctl.emit("info", f"command scale -> {round(self.scale * 100)}% (rc)")
        elif action in ("mode_next", "mode_prev"):
            step = 1 if action == "mode_next" else -1
            cur = ctl.command.mode
            i = CYCLE_MODES.index(cur) if cur in CYCLE_MODES else 0
            self._set_mode(CYCLE_MODES[(i + step) % len(CYCLE_MODES)])
        elif action == "wheel_next":
            self.manual_wheel = (self.manual_wheel + 1) % len(WHEELS)
        elif action == "wheel_prev":
            self.manual_wheel = (self.manual_wheel - 1) % len(WHEELS)
        elif action == "zero_angle":
            mode = ctl.command.mode
            if mode == "ackermann":
                self.steer_deg = 0.0
            elif mode == "crab":
                self.heading_deg = 0.0
            elif mode == "manual":
                ctl.set_manual_steer(WHEELS[self.manual_wheel % len(WHEELS)], 0.0)
        elif action == "field_toggle":
            pass                                    # reserved, as in the GUI
        elif action.startswith("mode_"):
            self._set_mode(action[5:])

    def _update_set_home_hold(self, on: bool, now: float):
        if not on:
            self._set_home_since = None
            self._set_home_fired = False
            return
        if self._set_home_since is None:
            self._set_home_since = now
            self.ctl.emit("info", f"RC Set Home: hold the switch {SET_HOME_HOLD_S:.0f} s "
                                  "(rover disabled, wheels straight) to re-zero the steering")
            return
        if self._set_home_fired or now - self._set_home_since < SET_HOME_HOLD_S:
            return
        self._set_home_fired = True
        if self.ctl.enabled:
            self.ctl.emit("warn", "RC Set Home refused: the rover is ENABLED -- disable it, "
                                  "align the wheels straight, then hold Set Home again")
            return
        self._do("set_home")

    def _home_and_connect(self):
        """Set Home, then Connect -- what the operator does in the GUI.

        set_home() disables the rover and writes the current wheel positions
        to every steering driver's flash as 0 deg. connect() then re-opens the
        bus, clears faults and pushes every volatile driver parameter (current
        and speed limits, PID gains) to all eight motors. That push matters:
        the drivers forget those parameters on every power cycle, so a motor
        powered after the server's own start-up connect is still running its
        firmware defaults until something pushes them again.

        The rover is left disabled. Enable is its own action.
        """
        ctl = self.ctl
        try:
            ctl.set_home()
            ok, msg = ctl.connect(auto_home=False)
            if ok:
                ctl.emit("info", "RC Set Home: homed, reconnected and "
                                 "parameters pushed -- Enable when ready")
            else:
                ctl.emit("error", f"RC Set Home: homed, but reconnect failed "
                                  f"({msg})")
        except Exception as e:  # noqa: BLE001 - never kill the caller
            ctl.emit("error", f"RC Set Home failed: {e}")
        finally:
            self._homing = False

    def _set_mode(self, mode: str):
        # "test" is deliberately not reachable from the handset: the bench
        # drives one motor at a time with the rover on stands, and that is not
        # something to switch into from a radio.
        if mode == "test" or mode not in VALID_MODES:
            return
        if mode != self.ctl.command.mode:
            self.ctl.set_mode(mode)
            self.steer_deg = 0.0
            self.heading_deg = self.ctl.command.heading_deg