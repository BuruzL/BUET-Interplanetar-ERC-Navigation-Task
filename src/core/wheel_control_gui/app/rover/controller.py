"""The controller: owns the bus, both motor groups, the control loop and the safety chain."""
from __future__ import annotations

import math
import os
import threading
import time
from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

from .protocol import (
    HOMING_AFFECTING_FAULT_BITS,
    Protocol,
    RUN_MODES,
    Reply,
    fault_names,
)
from .config import (
    CONFIG_PATH,
    PROJECT_DIR,
    RoverConfig,
    WHEELS,
)
from .kinematics import (
    CRAB_ENTRY_HEADING_DEG,
    EPS,
    ModuleTarget,
    _clamp,
    delta_angle,
    desaturate_rpm,
    max_wheel_speed_ms,
    ms_to_rpm,
    rpm_to_ms,
    snap_crab_heading,
    solve,
    spin_pose,
    swerve_arc_aim,
    swerve_arc_omega,
    solve_centered,
    wrap180,
)
from .transport import (
    BusError,
    CanLogger,
    can_tx_queue_len,
    is_tx_full,
    open_bus,
)
from .canlink import (
    bring_down_can,
    get_can_one_shot,
    get_can_state,
    restart_can,
    set_can_queue_len,
    setup_can_interface,
)
from .state import (
    Command,
    ModuleState,
    MotorState,
    TestState,
    VALID_MODES,
    move_towards,
)
from .rc import (
    RcLink,
    RcMapper,
)

class Controller:
    def __init__(self, cfg: RoverConfig, sim: bool = False,
                 config_path: str = CONFIG_PATH, backend: str = "can",
                 ros=None):
        self.cfg = cfg
        self.config_path = config_path
        self.sim = sim
        # "can" (this process owns can0), "sim", or "ros2_control": the bus is
        # ros2_control's (steadywin_hardware owns can0) and `ros` is the
        # RosBridge (ros2_bridge.py) the frames are translated through.
        self.backend = "sim" if sim else backend
        self.ros = ros
        # No link of our own to manage: simulated, or ros2_control holds it.
        self.no_link = self.sim or self.backend == "ros2_control"
        self.bus = None
        self.bus_desc = "not connected"
        self.connected = False

        self.steer: Dict[str, MotorState] = {
            w: MotorState(can_id=cfg.steer.ids[w]) for w in WHEELS}
        self.drive: Dict[str, MotorState] = {
            w: MotorState(can_id=cfg.drive.ids[w]) for w in WHEELS}
        self.modules: Dict[str, ModuleState] = {w: ModuleState() for w in WHEELS}

        self.enabled = False
        self.estop = False
        self.homed = False
        # Steering wheels that reported a homing-affecting fault (encoder or
        # hardware) since the last explicit Set Home. Non-empty blocks Enable
        # outright, regardless of self.homed or trust_driver_home -- see
        # _homed_enough. Cleared by set_home() for the wheels it homes, or by
        # acknowledge_drift() as a deliberate "trust it anyway".
        self._needs_rehome_ack: set = set()
        self.command = Command()
        # Command scale, 0.1..1.0. ONE value for every input: the browser used
        # to keep its own copy in a page variable and RcMapper kept another on
        # the Jetson, so the GUI's percentage and the handset's percentage
        # could drift apart silently -- and did, because the browser's reset
        # to its default on every page reload while the handset's did not.
        # Whoever changes it, everyone drives at it.
        self.scale = 0.6
        self.manual_steer: Dict[str, float] = {w: 0.0 for w in WHEELS}
        self.test = TestState()
        self.targets: Dict[str, ModuleTarget] = {
            w: ModuleTarget(0.0, 0.0, False) for w in WHEELS}

        # Chassis twist after slewing, in physical units.
        self.smoothed = {"vx": 0.0, "vy": 0.0, "omega": 0.0, "speed": 0.0}
        self.idle_since = 0.0
        self.recentering = False
        self.centered = True
        # Unit direction swerve last translated in: yaw held with no
        # translation aims the modules for an arc that way. Forward once the
        # rover has come to rest.
        self.swerve_aim_dir: Tuple[float, float] = (1.0, 0.0)
        # Spin mode holds the spin pattern at rest, so the modules are aimed
        # the moment the mode is entered. An explicit recentre lets go of it
        # until the next spin command.
        self.spin_parked = False
        self.braking = False
        self._brake_latched = False

        self.steer_ready = False
        self.watchdog_tripped = False
        self.motor_info: Dict[int, dict] = {}
        self.log: Deque[dict] = deque(maxlen=500)

        self._lock = threading.RLock()
        self._connect_lock = threading.Lock()
        self._idmap: Dict[int, Tuple[str, str]] = {}
        self._rebuild_idmap()
        self._tx_errors = 0
        self._rx_count = 0
        self._loop_hz = 0.0
        self._stop = threading.Event()
        self._threads: List[threading.Thread] = []
        self._poll_i = 0
        # (group, wheel) -> (last value sent, when). Drives _should_transmit.
        self._last_tx: Dict[Tuple[str, str], Tuple[Optional[float], float]] = {}
        self._disabled_tx_at = 0.0
        self._lost_motors: set = set()
        # Wheels waiting to be seen back online for auto-recovery, and a guard
        # against starting a second recovery pipeline while one is running.
        self._recovery_watch: set = set()
        self._recovery_in_progress = False
        # Whether every motor has been seen answering at least once since this
        # process started -- the "just powered on" moment safety.auto_start
        # hangs off. Latched, so the start-up sequence runs at most once.
        self._startup_seen = False
        self._can_log = CanLogger(cfg.can.channel)
        # One-shot as the interface last reported it, refreshed on every
        # connect. Cached because reading it shells out to `ip`, which has no
        # business running at the snapshot rate.
        self._link_one_shot: Optional[bool] = None

        # --- transmit pacing / jam handling ---------------------------------
        # _tx_hold_until pauses every transmit for a moment after the queue has
        # come back full, so the next control tick does not simply refill it.
        # _tx_tokens is a token bucket for can.tx_max_fps.
        self._tx_hold_until = 0.0
        self._tx_dropped = 0
        self._tx_full_events = 0
        self._tx_tokens = 0.0
        self._tx_tokens_at = time.monotonic()
        # Per-id receive rate, for the jam detector: id -> frames seen in the
        # window that started at _rx_window_at.
        self._rx_by_id: Dict[int, int] = {}
        self._rx_window_at = time.monotonic()
        self._rx_rate_by_id: Dict[int, float] = {}
        self._jam_id: Optional[int] = None
        self._jam_rate = 0.0
        self._jam_since = 0.0
        self._jam_warned_at = 0.0

        # Config autosave. Debounced rather than written on every keystroke:
        # dragging a slider can produce a burst of patches, and one flush a few
        # hundred milliseconds later is the same result with one write.
        self._cfg_dirty = threading.Event()
        self._cfg_saved_at = 0.0
        self._saver = threading.Thread(target=self._save_loop, name="cfg-save",
                                       daemon=True)
        self._saver.start()

        # The hand controller. Independent of the CAN bus: the sticks are worth
        # watching in the GUI whether or not any motor is talking, which is
        # exactly the situation you are in when you are trying to work out why
        # the rover is not moving.
        self.rc_map = RcMapper(self)
        self.rc = RcLink(self.emit, on_frame=self._on_rc_frame)
        # True while the handset is the thing driving. Latched here rather than
        # recomputed everywhere so the GUI, the arbitration and the "RC just
        # went away" handling all agree about who is in control.
        self.rc_driving = False
        self.rc.configure(cfg.rc)

    # -------------------------------------------------------------- save --
    def mark_config_dirty(self):
        """Queue a write of config.local.json. Safe to call as often as you
        like; the saver thread collapses a burst into one write."""
        self._cfg_dirty.set()

    def save_config_now(self) -> str:
        self._cfg_dirty.clear()
        path = self.cfg.save(self.config_path)
        self._cfg_saved_at = time.time()
        return path

    def _save_loop(self):
        while True:
            self._cfg_dirty.wait()
            time.sleep(0.4)                      # let a burst settle
            if not self.cfg.autosave:
                self._cfg_dirty.clear()
                continue
            try:
                self.save_config_now()
            except Exception as e:  # noqa: BLE001 - never kill the thread
                self._cfg_dirty.clear()
                self.emit("error", f"config autosave failed: {e}")

    # ---------------------------------------------------------------- log --
    def emit(self, level: str, msg: str):
        entry = {"t": time.time(), "level": level, "msg": msg}
        self.log.append(entry)
        print(f"[{level:5}] {msg}", flush=True)

    # ---------------------------------------------------- config plumbing --
    @property
    def proto(self) -> Protocol:
        return self.cfg.can.protocol

    def _rebuild_idmap(self):
        out: Dict[int, Tuple[str, str]] = {}
        for w in WHEELS:
            out[int(self.cfg.steer.ids[w])] = ("steer", w)
            out[int(self.cfg.drive.ids[w])] = ("drive", w)
        self._idmap = out

    def on_config_changed(self, patch: dict) -> dict:
        """Re-derive everything that is cached from the config.

        Changing a CAN id, a command code or the channel means the running bus
        no longer matches the config, so this reports whether a reconnect is
        needed rather than silently half-applying it.
        """
        touched_ids = bool(
            (patch.get("steer") or {}).get("ids")
            or (patch.get("drive") or {}).get("ids"))
        touched_bus = bool(
            (patch.get("can") or {}).get("channel")
            or (patch.get("can") or {}).get("bitrate")
            or (patch.get("can") or {}).get("protocol"))

        with self._lock:
            for w in WHEELS:
                self.steer[w].can_id = int(self.cfg.steer.ids[w])
                self.drive[w].can_id = int(self.cfg.drive.ids[w])
            self._rebuild_idmap()
            self._apply_tx_policy()
            dup = len(self._idmap) != len(WHEELS) * 2
            if dup:
                self.emit("error", "duplicate CAN ids in config -- two motors "
                                   "share an id, telemetry will be wrong")

        # Outside the lock: configure() joins the reader thread, and that
        # thread must never need a lock the caller is holding.
        if "rc" in (patch or {}):
            self.rc.configure(self.cfg.rc)

        needs = (touched_ids or touched_bus) and self.connected
        if needs:
            self.emit("warn", "CAN ids/bus changed -- press Connect to "
                              "re-open the bus with the new settings")
        return {"reconnect_required": needs, "duplicate_ids": dup}

    # ------------------------------------------------------------- bus io --
    def _apply_tx_policy(self):
        """Push can.tx_drop_on_full onto the open bus. Called on connect and on
        every config change, so the GUI toggle takes effect immediately."""
        if self.bus is not None and hasattr(self.bus, "drop_on_full"):
            self.bus.drop_on_full = bool(self.cfg.can.tx_drop_on_full)

    def _tx_allowed(self, now: float) -> bool:
        """Token bucket for can.tx_max_fps. 0 means no limit."""
        fps = float(self.cfg.can.tx_max_fps)
        if fps <= 0:
            return True
        elapsed = max(0.0, now - self._tx_tokens_at)
        self._tx_tokens_at = now
        # Cap the bucket at a tenth of a second's worth so a long pause cannot
        # bank enough credit to release a burst that defeats the whole point.
        self._tx_tokens = min(max(1.0, fps * 0.1), self._tx_tokens + elapsed * fps)
        if self._tx_tokens < 1.0:
            return False
        self._tx_tokens -= 1.0
        return True

    def _send(self, dev_id: int, data: bytes):
        """Put one frame on the bus, and never let a full queue become an
        exception the control loop has to care about.

        Three gates, cheapest first: the post-ENOBUFS hold, the optional
        frames/s cap, then the send itself. Anything refused here is counted,
        not raised -- every frame this server sends is repeated on the next
        tick, so dropping one is invisible, while raising turns a bus problem
        into a stalled control loop and a screenful of identical red lines.
        """
        if self.bus is None:
            return
        # Both gates are dormant on a healthy bus -- no hold pending, no frame
        # cap configured -- so check that first and skip the clock entirely.
        # This is the hottest path in the program: eight frames a tick, fifty
        # ticks a second, on a Jetson that has better things to do.
        if self._tx_hold_until or self.cfg.can.tx_max_fps > 0:
            now = time.monotonic()
            if now < self._tx_hold_until or not self._tx_allowed(now):
                self._tx_dropped += 1
                return
            if now >= self._tx_hold_until:
                self._tx_hold_until = 0.0
        can_id = self.proto.tx_id_flag | int(dev_id)
        try:
            self.bus.send(can_id, data)
            self._can_log.log(can_id, data)
        except Exception as e:  # noqa: BLE001
            if is_tx_full(e):
                self._note_tx_full()
                return
            self._tx_errors += 1
            if self._tx_errors % 50 == 1:
                self.emit("error", f"CAN tx failed (id {dev_id}): {e}")
            return

    def _note_tx_full(self):
        """Handle a full transmit queue: pause transmitting, and say something
        useful about it at most once every few seconds.

        The message names the node hogging the bus when the jam detector has
        found one, because that is the only fact that leads anywhere. A queue
        that is full because one motor is transmitting flat out cannot be
        fixed by a bigger queue, and telling the operator "tx failed" eight
        times a second actively hides that.
        """
        self._tx_full_events += 1
        self._tx_dropped += 1
        hold = max(0.0, float(self.cfg.can.tx_backoff_ms)) / 1000.0
        if hold:
            self._tx_hold_until = time.monotonic() + hold
        now = time.monotonic()
        if now - self._jam_warned_at < 5.0:
            return
        self._jam_warned_at = now
        if self._jam_id is not None:
            self.emit("error",
                      f"CAN transmit queue full -- id {self._jam_id} is "
                      f"flooding the bus at {self._jam_rate:,.0f} frames/s and "
                      "leaving no room for anything else. Power-cycle that "
                      "node or unplug it from the bus; a bigger queue cannot "
                      "fix this.")
        else:
            self.emit("warn",
                      "CAN transmit queue full -- frames are being dropped "
                      f"(x{self._tx_full_events}). Usually a node that is not "
                      "acknowledging: check motor power and bus wiring.")

    def _should_transmit(self, group: str, wheel: str, value: float,
                         deadband: float) -> bool:
        """Decide whether this motor's command is worth putting on the bus.

        Three rules, in order:

          * a motor that has stopped answering is probed slowly rather than
            commanded at the control rate. This is the one that matters: when a
            kill switch cuts motor power, every frame to those eight nodes goes
            unacknowledged, the controller retransmits each one indefinitely,
            and the transmit queue fills within a second or so -- which is the
            ENOBUFS storm.
          * a value that has not moved beyond its deadband is refreshed at
            idle_refresh_hz. A parked rover was resending four identical
            steering positions and four identical zero speeds fifty times a
            second for no reason.
          * anything genuinely new goes out immediately, so nothing here adds
            latency to an actual command.
        """
        st = (self.steer if group == "steer" else self.drive)[wheel]
        now = time.monotonic()
        key = (group, wheel)
        last_v, last_t = self._last_tx.get(key, (None, 0.0))

        # last_rx == 0 means we have never heard from it, so this is start-up
        # and it needs commanding normally to elicit a first reply.
        if st.last_rx and not st.online:
            hz = max(0.2, float(self.cfg.can.offline_probe_hz))
            if now - last_t < 1.0 / hz:
                return False
        elif last_v is not None and abs(value - last_v) <= deadband:
            hz = max(1.0, float(self.cfg.can.idle_refresh_hz))
            if now - last_t < 1.0 / hz:
                return False

        self._last_tx[key] = (value, now)
        return True

    # ---------------------------------------------------------- bus log --
    def _default_log_path(self) -> str:
        """A fresh timestamped file per session, so nothing is ever
        overwritten and traces can be lined up against the event log."""
        base = self.cfg.can.log_dir or "can_logs"
        if not os.path.isabs(base):
            base = os.path.join(PROJECT_DIR, base)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        return os.path.join(base, f"candump-{stamp}.log")

    def start_can_log(self, path: Optional[str] = None) -> dict:
        """Begin writing every frame to a candump-format trace."""
        self._can_log.iface_name = "sim0" if self.sim else self.cfg.can.channel
        target = path or self._default_log_path()
        try:
            self._can_log.start(target)
        except Exception as e:  # noqa: BLE001
            self.emit("error", f"CAN log could not be opened: {e}")
            return {"ok": False, "error": str(e), **self._can_log.status()}
        self.emit("info", f"CAN log started: {target}")
        return {"ok": True, **self._can_log.status()}

    def stop_can_log(self) -> dict:
        was = self._can_log.path
        frames = self._can_log.frames
        self._can_log.stop()
        if was:
            self.emit("info", f"CAN log stopped: {was} ({frames} frames)")
        return {"ok": True, **self._can_log.status()}

    def _send_steer(self, wheel: str, data: bytes):
        self._send(self.cfg.steer.ids[wheel], data)

    def _send_drive(self, wheel: str, data: bytes):
        self._send(self.cfg.drive.ids[wheel], data)

    def connect(self, auto_home: bool = False) -> Tuple[bool, str]:
        # One connect at a time: the start-up auto-connect, auto-start,
        # auto-recover and the Connect button can all land together, and a
        # second connect tearing the bus down mid parameter push helps no one.
        with self._connect_lock:
            return self._connect(auto_home)

    def _connect(self, auto_home: bool) -> Tuple[bool, str]:
        with self._lock:
            self.disconnect()
            self._ensure_one_shot()
            steer_ids = [self.cfg.steer.ids[w] for w in WHEELS]
            drive_ids = [self.cfg.drive.ids[w] for w in WHEELS]
            try:
                self.bus = open_bus(self.sim, self.cfg.can.channel,
                                    self.cfg.can.bitrate, self.proto,
                                    steer_ids, drive_ids,
                                    backend=self.backend, ros=self.ros,
                                    cfg=self.cfg)
            except BusError as e:
                self.emit("error", f"bus open failed: {e}")
                return False, str(e)
            except Exception as e:  # noqa: BLE001
                self.emit("error", f"bus open failed: {e}")
                return False, str(e)

            self.bus_desc = self.bus.describe()
            self._apply_tx_policy()
            self.connected = True
            self._rebuild_idmap()
            self._stop.clear()
            self._threads = [
                threading.Thread(target=self._rx_loop, name="can-rx", daemon=True),
                threading.Thread(target=self._control_loop, name="control", daemon=True),
                threading.Thread(target=self._poll_loop, name="poll", daemon=True),
            ]
            for t in self._threads:
                t.start()
            self.emit("info", f"CAN up: {self.bus_desc}")
            if self.cfg.can.log_enabled and not self._can_log.enabled:
                self.start_can_log()
            self._check_tx_queue(auto_fix=self.cfg.can.auto_fix_tx_queue)
            self._check_one_shot()

        self.clear_faults()
        time.sleep(0.05)
        self.read_motor_info()
        self.push_all_params()
        # Fill in any gain the operator has never explicitly set from what the
        # driver reports right now, so a hard power cycle that reset the
        # driver's own gains to a stiffer firmware default gets captured once
        # and then actively restored by push_all_params on every connect after
        # this one -- instead of silently being left however the driver came
        # back, which is what "jerky and hard after the kill switch" is.
        self.capture_gains()
        if auto_home:
            self.set_home()
        return True, self.bus_desc

    def disconnect(self):
        if not self.connected:
            return
        self._stop.set()
        for t in self._threads:
            t.join(timeout=0.5)
        self._threads = []
        try:
            if self.bus:
                for w in WHEELS:
                    self._send_drive(w, Protocol.read(self.proto.disable))
                    self._send_steer(w, Protocol.read(self.proto.disable))
                self.bus.shutdown()
        except Exception:
            pass
        self.bus = None
        self.connected = False
        self.enabled = False
        self.emit("info", "CAN closed")

    # ------------------------------------------------------------- link ----
    def _check_tx_queue(self, auto_fix: bool = False) -> Optional[int]:
        """Read the interface's transmit queue depth and, if it is below
        tx_queue_warn_below, either fix it on the spot (auto_fix) or just warn.
        Returns the length as last observed, or None in --sim."""
        if self.no_link:
            return None
        qlen = can_tx_queue_len(self.cfg.can.channel)
        if qlen is None or qlen >= self.cfg.can.tx_queue_warn_below:
            return qlen
        if auto_fix:
            ok, msg = self.fix_tx_queue()
            self.emit("info" if ok else "warn",
                      f"{self.cfg.can.channel} tx queue was only {qlen} frames "
                      f"-- {msg}")
            return can_tx_queue_len(self.cfg.can.channel)
        self.emit("warn",
                  f"{self.cfg.can.channel} tx queue is only {qlen} frames -- a "
                  "node that stops answering can overrun it and every write "
                  "starts failing with ENOBUFS. Fix it from Setup -> CAN & "
                  f"protocol, or: sudo ip link set {self.cfg.can.channel} "
                  f"txqueuelen {self.cfg.can.tx_queue_target}")
        return qlen

    def _ensure_one_shot(self):
        """Put the link in the ctrlmode the config asks for, before opening it.

        This runs on every connect, and it is what makes the ENOBUFS fix stick
        without anyone having to remember it. One-shot lives on the interface,
        not in this process, so a link brought up by systemd, by udev, by a
        previous run or by hand has whatever mode it was given -- and the
        failure only shows up later, as "No buffer space available" the first
        time a motor is unpowered.

        Deliberately placed before the socket is opened, so it can cycle the
        link (which a ctrlmode change requires) without disconnecting anything
        and without re-entering connect().
        """
        if self.no_link:
            return
        want = bool(self.cfg.can.one_shot)
        actual = get_can_one_shot(self.cfg.can.channel)
        self._link_one_shot = actual
        if actual is None or actual == want:
            return
        # Both directions. The early return here used to be `not
        # self.cfg.can.one_shot`, so turning one-shot OFF in the config did
        # nothing at all: the link kept the mode it already had, the snapshot
        # reported the config's wish rather than the hardware, and frames went
        # on being discarded instead of retried with nothing to say so.
        self.emit("warn", f"{self.cfg.can.channel} is in one-shot mode but the "
                          f"config asks for it {'on' if want else 'off'} "
                          "-- cycling the link to apply it"
                  if actual else
                  f"{self.cfg.can.channel} is not in one-shot mode "
                  "-- cycling the link to apply it")
        ok, msg = setup_can_interface(self.cfg.can.channel, self.cfg.can.bitrate,
                                      self.cfg.can.tx_queue_target, want)
        self.emit("info" if ok else "error", f"one-shot: {msg}")
        self._link_one_shot = get_can_one_shot(self.cfg.can.channel)

    def _check_one_shot(self):
        """Warn when the interface disagrees with the config about one-shot.

        Worth checking on every connect because the setting lives on the link,
        not in this process: an interface brought up by systemd, udev or a
        previous run keeps whatever ctrlmode it was given, so the config can
        say one-shot is on while the hardware has never heard of it.
        """
        if self.no_link:
            return
        actual = get_can_one_shot(self.cfg.can.channel)
        self._link_one_shot = actual
        if actual is None or actual == bool(self.cfg.can.one_shot):
            return
        if self.cfg.can.one_shot:
            self.emit("warn",
                      f"{self.cfg.can.channel} is NOT in one-shot mode even "
                      "though the config asks for it -- the link was brought "
                      "up elsewhere. Press One-shot in Setup -> CAN & protocol "
                      "to apply it.")
        else:
            self.emit("info",
                      f"{self.cfg.can.channel} is in one-shot mode "
                      "(unacknowledged frames are dropped, not retried)")

    def fix_tx_queue(self) -> Tuple[bool, str]:
        """Raise the transmit queue to tx_queue_target right now. Live, no
        link down/up, works whether or not the bus is currently open."""
        if self.no_link:
            return False, self._no_link_msg("interface")
        return set_can_queue_len(self.cfg.can.channel, self.cfg.can.tx_queue_target)

    def bring_can_up(self) -> Tuple[bool, str]:
        if self.no_link:
            return False, self._no_link_msg("bus")
        ok, msg = setup_can_interface(self.cfg.can.channel, self.cfg.can.bitrate,
                                      self.cfg.can.tx_queue_target,
                                      self.cfg.can.one_shot)
        self.emit("info" if ok else "error", f"CAN bring-up: {msg}")
        return ok, msg

    def bring_can_down(self) -> Tuple[bool, str]:
        if self.no_link:
            return False, self._no_link_msg("bus")
        self.trigger_estop()
        ok, msg = bring_down_can(self.cfg.can.channel)
        self.emit("warn" if ok else "error", f"CAN bring-down: {msg}")
        return ok, msg

    def link_state(self) -> str:
        if self.backend == "ros2_control":
            return "ROS2_CONTROL"
        return "SIM" if self.sim else get_can_state(self.cfg.can.channel)

    def _no_link_msg(self, what: str) -> str:
        if self.backend == "ros2_control":
            return (f"not available in ros2_control mode -- steadywin_hardware "
                    f"owns the CAN {what}")
        return f"no real CAN {what} in simulation mode"

    def set_one_shot(self, on: bool) -> Tuple[bool, str]:
        """Turn the controller's one-shot transmit mode on or off.

        One-shot is the setting that makes ENOBUFS structurally impossible on
        the "nobody is answering" path: the controller tries each frame once
        and discards it rather than retransmitting an unacknowledged frame for
        ever, so the queue cannot back up behind a dead node. Nothing here
        needs the retries -- every command is resent on the next control tick.

        It is a ctrlmode change, which the kernel only accepts while the link
        is down, so this E-STOPs, closes the bus, cycles the link and re-opens
        it. The rover is left disabled on purpose: it must be re-armed
        deliberately rather than starting to move again by itself.
        """
        if self.no_link:
            return False, self._no_link_msg("interface")
        was_connected = self.connected
        self.trigger_estop("changing CAN one-shot mode")
        self.disconnect()
        self.cfg.can.one_shot = bool(on)
        self.mark_config_dirty()
        ok, msg = setup_can_interface(self.cfg.can.channel, self.cfg.can.bitrate,
                                      self.cfg.can.tx_queue_target, bool(on))
        if not ok:
            self.emit("error", f"one-shot change failed: {msg}")
            return False, msg
        if was_connected:
            self.connect()
        state = "on" if on else "off"
        self.emit("info", f"one-shot transmit {state} -- {msg}")
        return True, f"one-shot {state}"

    def recover_bus(self) -> Tuple[bool, str]:
        """Get the bus working again after a jam, a bus-off or an ENOBUFS
        storm, without dropping to a terminal.

        Order matters: stop commanding before touching the link, clear the
        controller's own error state, then rebuild the interface from the
        current config (bitrate, queue length, one-shot) and re-open it. The
        rover comes back disabled and has to be re-armed.
        """
        if self.no_link:
            return False, self._no_link_msg("bus")
        was_connected = self.connected
        self.trigger_estop("recovering the CAN bus")
        self.disconnect()
        restart_can(self.cfg.can.channel)
        ok, msg = setup_can_interface(self.cfg.can.channel, self.cfg.can.bitrate,
                                      self.cfg.can.tx_queue_target,
                                      self.cfg.can.one_shot)
        if not ok:
            self.emit("error", f"bus recovery failed: {msg}")
            return False, msg
        with self._lock:
            self._tx_hold_until = 0.0
            self._tx_full_events = 0
            self._tx_dropped = 0
            self._tx_errors = 0
            self._jam_id, self._jam_rate, self._jam_since = None, 0.0, 0.0
            self._rx_by_id = {}
            self._rx_rate_by_id = {}
        if was_connected:
            self.connect()
        self.emit("info", f"bus recovered: {msg}")
        return True, msg

    # --------------------------------------------------------- jam watch --
    # One misbehaving node can transmit flat out and take the whole bus with
    # it: CAN arbitration is won by the lowest id, and a node that never stops
    # talking never gives anyone else a gap to start in. Every symptom of that
    # shows up somewhere unhelpful -- ENOBUFS on transmit, every other motor
    # marked offline, the link going bus-off -- and none of them names the node
    # responsible. Counting received frames per id does, in one line.
    #
    # The threshold is deliberately not a share of the bus: a healthy rover is
    # eight motors answering polls at a handful of frames a second each, so
    # anything sustaining hundreds of frames a second on one id is wrong by
    # any reading.
    JAM_FRAMES_PER_S = 300.0
    JAM_WINDOW_S = 0.5

    def _note_rx_id(self, can_id: int, now: float):
        self._rx_by_id[can_id] = self._rx_by_id.get(can_id, 0) + 1
        span = now - self._rx_window_at
        if span < self.JAM_WINDOW_S:
            return
        self._rx_rate_by_id = {i: n / span for i, n in self._rx_by_id.items()}
        self._rx_by_id = {}
        self._rx_window_at = now

        worst_id, worst_rate = None, 0.0
        for i, rate in self._rx_rate_by_id.items():
            if rate > worst_rate:
                worst_id, worst_rate = i, rate

        if worst_id is not None and worst_rate >= self.JAM_FRAMES_PER_S:
            first = self._jam_id != worst_id
            self._jam_id, self._jam_rate = worst_id, worst_rate
            if first:
                self._jam_since = now
                name = self._describe_id(worst_id)
                self.emit("error",
                          f"id {worst_id} ({name}) is flooding the bus at "
                          f"{worst_rate:,.0f} frames/s -- nothing else can get "
                          "a frame out. Power-cycle that node or unplug it "
                          "from the bus.")
        elif self._jam_id is not None:
            was = self._jam_id
            self._jam_id, self._jam_rate, self._jam_since = None, 0.0, 0.0
            self.emit("info", f"id {was} has stopped flooding -- bus is clear")

    def _describe_id(self, can_id: int) -> str:
        entry = self._idmap.get(can_id)
        if entry:
            group, wheel = entry
            return f"{wheel} {group}"
        return "not in this config"

    # ------------------------------------------------------------ rx loop --
    def _rx_loop(self):
        while not self._stop.is_set():
            try:
                frame = self.bus.recv(timeout=0.05)
            except Exception:
                time.sleep(0.02)
                continue
            if frame is None:
                continue
            self._can_log.log(frame.can_id, frame.data)
            if not self.no_link:
                self._note_rx_id(frame.can_id, time.monotonic())
            # Slave replies always carry StdID == Dev_addr; anything with the
            # marker bit is our own master traffic echoed back.
            if frame.can_id & self.proto.tx_id_flag:
                continue
            entry = self._idmap.get(frame.can_id)
            if entry is None:
                continue
            rep = self.proto.decode(frame.can_id, frame.data)
            if rep is None:
                continue
            self._rx_count += 1
            self._fold(entry[0], entry[1], rep)

    def _fold(self, group: str, wheel: str, r: Reply):
        st = (self.steer if group == "steer" else self.drive)[wheel]
        with self._lock:
            # A motor that was offline and is answering again has, as far as we
            # can tell, just rebooted -- the kill switch went back on, or its
            # power was re-made. It comes back not knowing anything we told it,
            # so the commanded angle we have been holding for it is stale and
            # must not be sent as-is. _resync_steer below re-seats it on the
            # position the motor actually reports.
            returning = bool(st.last_rx) and not st.online
            st.last_rx = time.monotonic()
            st.online = True
            st.rx_count += 1
            if r.voltage_V is not None:
                st.voltage_V = r.voltage_V
            if r.bus_current_A is not None:
                st.bus_current_A = r.bus_current_A
            if r.iq_A is not None:
                st.iq_A = r.iq_A
            if r.temperature_C is not None:
                st.temperature_C = r.temperature_C
            if r.run_mode is not None:
                st.run_mode = r.run_mode
            if r.fault_code is not None:
                if r.fault_code and r.fault_code != st.fault_code:
                    names = ",".join(fault_names(r.fault_code))
                    self.emit("error", f"{group} {wheel}: fault {names}")
                    if self.cfg.safety.estop_on_fault and not self.estop:
                        self._estop_locked(f"{group} {wheel} fault {names}")

                    # A NEW fault means the last few moments of this motor's
                    # behaviour are unaccounted for -- exactly what a kill
                    # switch produces, and it does not require the motor to
                    # have gone fully silent first: a brief brownout can drop
                    # a fault frame and recover within one poll cycle, well
                    # under offline_after_s, so the "reappeared after being
                    # offline" resync path below never fires for it. Re-seat
                    # the commanded angle on the measured one right here, on
                    # every new fault, so whatever was requested before the
                    # fault is never sent as a step the instant the fault
                    # clears -- that snap is the jerk.
                    if group == "steer":
                        self._resync_steer(wheel, f"fault {names}")
                    else:
                        self.drive[wheel].target_rpm = 0.0
                        self.drive[wheel].target_iq_A = 0.0
                        self._last_tx.pop(("drive", wheel), None)

                    # Encoder or hardware faults specifically mean the STEERING
                    # zero this motor is reporting may no longer be the zero it
                    # was homed to -- the physical failure mode is a rotor that
                    # is not provably at rest while power collapses. Homing is
                    # not to be trusted again for this wheel until the operator
                    # makes an explicit call.
                    if group == "steer" and any(
                            r.fault_code & (1 << b)
                            for b in HOMING_AFFECTING_FAULT_BITS):
                        was_trusted = wheel not in self._needs_rehome_ack
                        self._needs_rehome_ack.add(wheel)
                        if was_trusted:
                            self.emit(
                                "error",
                                f"{wheel} steer: fault {names} -- its zero is "
                                "no longer trusted. Re-home it (align the "
                                "wheel and press Set Home) or acknowledge the "
                                "possible drift before enabling again.")
                st.fault_code = r.fault_code
            if r.speed_rpm is not None:
                sign = -1.0 if (group == "drive"
                                and self.cfg.drive.invert.get(wheel)) else 1.0
                st.speed_rpm = r.speed_rpm * sign
            if r.multiturn_counts is not None:
                st.raw_counts = r.multiturn_counts
                if group == "steer":
                    st.angle_deg = self._counts_to_deg(wheel, r.multiturn_counts)
                    if returning:
                        self._resync_steer(wheel, "back on the bus")
            if r.gain is not None and r.cmd in self.proto.gain_codes:
                self.motor_info.setdefault(st.can_id, {})[f"gain_{r.cmd:02X}"] = \
                    round(r.gain, 5)
            if r.torque_constant is not None:
                self.motor_info.setdefault(st.can_id, {}).update(
                    pole_pairs=r.pole_pairs,
                    torque_constant=round(r.torque_constant, 4),
                    gear_ratio=r.gear_ratio)

    def _resync_steer(self, wheel: str, why: str):
        """Re-seat a module's commanded angle on where the wheel actually is.

        Everything the rate limiter does is relative to target_angle_deg -- the
        angle we commanded last tick -- so that value has to mean something. It
        stops meaning anything the moment a motor loses power: the wheel is
        wherever it was left, the driver comes back with its own idea of where
        that is, and the stale command is an instruction to make up the whole
        difference at once. That is the jerk after the kill switch goes back
        on, and it is worse the further the wheel was turned.

        Seeding the command from the measured angle makes the first thing the
        motor hears after a reboot "stay exactly where you are". Any real
        steering request then ramps from there under the usual rate and
        acceleration limits.
        """
        mod = self.modules[wheel]
        measured = self.steer[wheel].angle_deg
        before = mod.target_angle_deg
        mod.target_angle_deg = measured
        mod.steer_rate_deg_s = 0.0
        self.manual_steer[wheel] = measured
        self._last_tx.pop(("steer", wheel), None)
        if abs(delta_angle(before, measured)) > 1.0:
            self.emit("warn",
                      f"{wheel} steer {why}: it is at {measured:+.1f} deg but "
                      f"was being commanded to {before:+.1f} deg -- holding "
                      "the measured angle instead of snapping to the old one")

    def resync_all_steer(self, why: str = "re-sync"):
        """Re-seat every module on its measured angle. Used when arming, so
        enabling can never begin with a step."""
        with self._lock:
            for w in WHEELS:
                if self.steer[w].rx_count:
                    self._resync_steer(w, why)

    # --------------------------------------------------- angle <-> counts --
    def _counts_per_deg(self) -> float:
        s = self.cfg.steer
        return max(1, int(s.counts_per_rev)) * (s.gear_ratio or 1.0) / 360.0

    def _deg_to_counts(self, wheel: str, deg: float) -> int:
        s = self.cfg.steer
        d = deg + float(s.trim_deg.get(wheel, 0.0))
        if s.invert.get(wheel):
            d = -d
        return int(round(d * self._counts_per_deg()))

    def _counts_to_deg(self, wheel: str, counts: int) -> float:
        s = self.cfg.steer
        d = counts / self._counts_per_deg()
        if s.invert.get(wheel):
            d = -d
        return d - float(s.trim_deg.get(wheel, 0.0))

    # ------------------------------------------------------- control loop --
    def _control_loop(self):
        next_t = time.monotonic()
        last = next_t
        while not self._stop.is_set():
            period = 1.0 / max(1.0, float(self.cfg.can.control_hz))
            try:
                now = time.monotonic()
                dt = min(0.25, max(1e-4, now - last))
                last = now
                self._loop_hz = 1.0 / dt
                self._rc_supervise()
                self._control_step(dt)
                if self.ros is not None:
                    # ros2_control: publish cmd_vel / joint commands, pick
                    # the drive owner, mirror E-STOP to twist_mux.
                    self.ros.on_control_tick(self)
            except Exception as e:  # noqa: BLE001
                self.emit("error", f"control loop: {e}")
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
            if time.monotonic() - next_t > 0.5:
                next_t = time.monotonic()

    def _force_disable_now(self, why: str):
        """Put every motor into disable RIGHT NOW, ignoring every rate limit.

        _disable_all only repeats the disable at disabled_refresh_hz, which is
        right for holding a stopped rover quiet but wrong for the moment power
        is cut: the frames have to be going out from that instant and keep
        going out, so that whenever a driver does come back up the very first
        thing it hears is "stay off". Without that it boots energised, holds
        or jerks to whatever it thinks it should, and the wheel has moved
        before anything re-homes it -- which is the drift.
        """
        self.enabled = False
        self._disabled_tx_at = 0.0        # let _disable_all fire again at once
        for w in WHEELS:
            self._send_drive(w, Protocol.read(self.proto.disable))
            self._send_steer(w, Protocol.read(self.proto.disable))
        self._last_tx.clear()
        self.emit("warn", f"motors disabled: {why}")

    def _disable_all(self):
        """Hold everything stopped.

        The disable frames are repeated at disabled_refresh_hz, not at the
        control rate. Sitting disabled used to put eight frames a tick on the
        bus -- four hundred a second, none of which any motor needs more than
        once. With motor power cut none of them are ACKed either, so they were
        also the fastest way to fill the transmit queue.
        """
        now = time.monotonic()
        hz = max(0.2, float(self.cfg.can.disabled_refresh_hz))
        if now - self._disabled_tx_at >= 1.0 / hz:
            self._disabled_tx_at = now
            for w in WHEELS:
                self._send_drive(w, Protocol.read(self.proto.disable))
                self._send_steer(w, Protocol.read(self.proto.disable))
            # Anything held in the pacing table is stale once the motors have
            # been told to stop; the next real command must go out at once.
            self._last_tx.clear()

        for w in WHEELS:
            self.modules[w].target_speed_ms = 0.0
            self.modules[w].commanded_speed_ms = 0.0
            self.steer[w].target_angle_deg = 0.0
            self.drive[w].target_rpm = 0.0
            self.drive[w].target_iq_A = 0.0
        for k in self.smoothed:
            self.smoothed[k] = 0.0
        self._brake_latched = False

    def _track_motor_health(self) -> bool:
        """Keep track of which commanded motors are answering, and notice when
        the missing ones come back. Returns True while any are missing.

        This runs on EVERY control tick, enabled or not, and that is the whole
        point. It used to run only while enabled, from inside the branch that
        disables on motor loss -- so the moment it disabled the rover, the
        early return for "not enabled" at the top of _control_step ran first on
        every following tick and this never executed again. The record of what
        was lost froze at that instant and nothing could ever observe the
        motors coming back, which is why recovery only ever happened when
        somebody pressed Connect by hand.
        """
        lost = {w for w in WHEELS
                if (self.steer[w].last_rx and not self.steer[w].online)
                or (self.drive[w].last_rx and not self.drive[w].online)}
        new = lost - self._lost_motors
        self._lost_motors = lost

        if new:
            self._recovery_watch |= new
            self.emit("error", f"motor(s) off the bus: {'/'.join(sorted(new))}")
            # Power is gone. Disable immediately and keep the disable going out
            # so a driver that comes back finds itself switched off, not live.
            self._force_disable_now(f"{'/'.join(sorted(new))} off the bus")
        elif not lost and self._recovery_watch and not self._recovery_in_progress:
            back = sorted(self._recovery_watch)
            self._recovery_watch = set()
            self._start_recovery(back)

        if not self._startup_seen and not lost and all(
                self.steer[w].online and self.drive[w].online for w in WHEELS):
            self._startup_seen = True
            if self.cfg.safety.auto_start:
                self._start_auto_start()
        return bool(lost)

    def _start_auto_start(self):
        """Every motor is answering for the first time since start-up: run
        connect -> set home -> enable, on its own thread for the same reason
        recovery does (connect restarts the control thread this runs on)."""
        if self._recovery_in_progress:
            return
        self._recovery_in_progress = True
        self.emit("info", "all 8 motors answering -- auto-start: "
                          "connect -> set home -> enable")
        threading.Thread(target=self._auto_start_worker, name="auto-start",
                         daemon=True).start()

    def _auto_start_worker(self):
        try:
            time.sleep(max(0.0, float(self.cfg.safety.recovery_settle_s)))
            if self.estop:
                self.emit("warn", "auto-start skipped: E-STOP is latched -- "
                                  "Connect, Set Home and Enable yourself")
                return

            # 1. Connect: clear faults, re-read, push every volatile parameter.
            ok, msg = self.connect(auto_home=False)
            if not ok:
                self.emit("error", f"auto-start: connect failed ({msg}) -- "
                                   "press Connect yourself")
                return

            # 2. Set Home: wherever the wheels are sitting becomes 0 deg.
            self.set_home()

            # 3. Enable.
            if self.estop:
                self.emit("warn", "auto-start: E-STOP latched during start-up "
                                  "-- homed, but left disabled")
            elif not self.enable(True):
                self.emit("warn", "auto-start: homed, but Enable was refused "
                                  "-- see the reason just above")
            else:
                self.emit("info", "auto-start: connected, homed and enabled")
        except Exception as e:  # noqa: BLE001
            self.emit("error", f"auto-start failed: {e}")
        finally:
            self._recovery_in_progress = False

    def _auto_home_allowed(self) -> bool:
        """Automatic Set Home during recovery: safety.auto_home_on_recover, on
        every backend. On ros2_control steadywin_hardware still only captures
        the zero with the motors released (the recovery disables them first)."""
        return bool(self.cfg.safety.auto_home_on_recover)

    def _start_recovery(self, back: List[str]):
        """Every motor that went missing is answering again.

        Do what pressing Connect does -- clear faults, re-read the drivers,
        re-push every volatile parameter, recapture any gain that reset --
        then optionally re-home, then enable. On its own thread: connect()
        closes and restarts the worker threads, including the control thread
        this is called from, and a thread cannot join itself.
        """
        if not self.cfg.safety.auto_recover:
            self.emit("warn", f"{'/'.join(back)} back on the bus -- auto-recover "
                              "is off, so press Connect then Enable yourself "
                              "(Setup -> Safety to turn it on)")
            return
        if self._recovery_in_progress:
            return
        self._recovery_in_progress = True
        steps = "reconnect"
        if self._auto_home_allowed():
            steps += " + set home"
        steps += " + enable"
        self.emit("info", f"{'/'.join(back)} back on the bus -- recovering "
                          f"automatically ({steps})")
        threading.Thread(target=self._recovery_worker, name="recover",
                         daemon=True).start()

    def recover_now(self) -> dict:
        """Run the recovery sequence on demand -- disable, set home, connect,
        enable -- the same one that runs by itself when the motors come back.

        This is what Enable should do when a plain enable cannot work: the bus
        is shut, a wheel's zero is not trusted, or the rover has just come back
        from a power cut. One button, the whole sequence, in the right order.
        """
        if self._recovery_in_progress:
            return {"ok": False, "busy": True,
                   "msg": "a recovery is already running"}
        self._recovery_in_progress = True
        self._recovery_watch = set()
        steps = "disable -> " + (
            "set home -> " if self._auto_home_allowed() else "")
        self.emit("info", f"recovery requested: {steps}connect -> enable")
        threading.Thread(target=self._recovery_worker, name="recover",
                         daemon=True).start()
        return {"ok": True, "msg": f"{steps}connect -> enable"}

    def _recovery_worker(self):
        """Disable, set home, connect, enable -- in that order.

        The order is the whole point. The motors are de-energised first so
        nothing moves while the rest runs; home is taken while they are still
        free and sitting where the power cut left them; only then is the bus
        re-opened (which re-pushes the gains that reset) and the rover armed.
        """
        try:
            # One motor answering is not proof the rest are stable yet.
            time.sleep(max(0.0, float(self.cfg.safety.recovery_settle_s)))

            # 1. Off. They have just booted; make sure they are not holding.
            self._force_disable_now("motors back -- disabling before recovery")
            time.sleep(0.1)

            # 2. Home, while they are still free (safety.auto_home_on_recover):
            #    wherever the wheels are sitting becomes 0 deg.
            if self._auto_home_allowed():
                self.set_home()

            # 3. Connect: clear faults, re-read, re-push every volatile
            #    parameter, recapture any gain that reset.
            ok, msg = self.connect(auto_home=False)
            if not ok:
                self.emit("error", f"auto-recover: reconnect failed ({msg}) -- "
                                   "press Connect yourself")
                return

            # 4. Enable.
            if not self.enable(True):
                self.emit("warn", "auto-recover: reconnected, but Enable was "
                                  "refused -- see the reason just above")
            else:
                self.emit("info", "auto-recover: back up and enabled")
        except Exception as e:  # noqa: BLE001
            self.emit("error", f"auto-recover failed: {e}")
        finally:
            self._recovery_in_progress = False

    def _control_step(self, dt: float):
        with self._lock:
            cfg = self.cfg
            now = time.monotonic()

            # Always, whether enabled or not -- this is what notices the motors
            # coming back and kicks off automatic recovery.
            motors_lost = self._track_motor_health()

            if self.estop or not self.enabled:
                self._disable_all()
                self.braking = False
                return

            self.braking = bool(self.command.brake)

            if motors_lost and cfg.safety.disable_on_motor_loss:
                self.emit("warn", "disabling: "
                                  f"{'/'.join(sorted(self._lost_motors))} "
                                  "off the bus")
                self.enabled = False
                self._disable_all()
                return

            expired = (now - self.command.stamp) * 1000.0 > cfg.safety.watchdog_ms
            if expired and not self.watchdog_tripped:
                self.emit("warn", "command watchdog expired -- drive speeds zeroed")
            self.watchdog_tripped = expired

            if self.command.mode == "test":
                self._test_step(now, dt)
                return

            targets = self._solve_targets(dt, expired)
            self.targets = targets
            self._commit(targets, dt, expired)

    # --- chassis level ------------------------------------------------------
    def _speed_limits(self) -> Tuple[float, float, float]:
        """(forward, strafe, yaw) ceilings, boost applied, never above Safety."""
        m = self.cfg.motion
        s = self.cfg.safety
        boost = m.boost_multiplier if self.command.boost else 1.0
        return (min(m.max_linear_speed_ms * boost, s.max_body_speed_ms),
                min(m.max_strafe_speed_ms * boost, s.max_body_speed_ms),
                min(m.max_yaw_rate_rads, s.max_body_omega_rads))

    def _slew_twist(self, dt: float, expired: bool):
        """Ramp the chassis command toward what was asked, one axis at a time.

        A held brake collapses it immediately instead: ramping down over
        velocity_slew_time would keep driving the wheels for a third of a second
        after the brake went on, and a brake is not a throttle release.
        """
        c = self.command
        lin, strafe, yaw = self._speed_limits()
        want = {
            "vx": _clamp(c.vx, -lin, lin),
            "vy": _clamp(c.vy, -strafe, strafe),
            "omega": _clamp(c.omega, -yaw, yaw),
            "speed": _clamp(c.speed, -lin, lin),
        }
        if c.brake or expired:
            want = {k: 0.0 for k in want}
        if c.brake:
            self.smoothed = {k: 0.0 for k in self.smoothed}
            return

        t = self.cfg.motion.velocity_slew_time_s
        if t <= 1e-4:
            self.smoothed.update(want)
            return
        step = {"vx": lin, "vy": strafe, "omega": yaw, "speed": lin}
        for k, target in want.items():
            self.smoothed[k] = move_towards(self.smoothed[k], target,
                                            max(step[k], EPS) * dt / t)

    def drive_twist(self) -> Tuple[float, float, float]:
        """The slewed (vx, vy, omega) the wheels are actually given. In swerve
        the yaw is coupled to the translation, so swerve arcs but never turns
        on the spot -- that is Spin mode. Shared with the ros2_control path so
        both backends drive swerve the same way."""
        s = self.smoothed
        omega = s["omega"]
        if self.command.mode == "swerve":
            omega = swerve_arc_omega(self.cfg, s["vx"], s["vy"], omega,
                                     self._speed_limits()[2])
        return s["vx"], s["vy"], omega

    def _command_is_idle(self) -> bool:
        """True when nothing at all is being asked of the rover.

        The reference controller tests the magnitude of the whole chassis
        twist against steer_hold_threshold, so a small push on two axes at
        once still counts as a command. Ackermann and crab additionally carry
        a steering POSITION that is not part of that twist: without checking
        it, holding the steering over with the throttle closed would read as
        idle and the centring sweep would fight the control.
        """
        m = self.cfg.motion
        s = self.smoothed
        thr = max(m.steer_hold_threshold_ms, 1e-4)
        mag = math.sqrt(s["vx"] ** 2 + s["vy"] ** 2
                        + s["omega"] ** 2 + s["speed"] ** 2)
        if mag > thr:
            return False

        c = self.command
        tol = m.centered_tolerance_deg
        if c.mode == "ackermann" and abs(c.steer_deg) > tol:
            return False
        if c.mode == "crab" and abs(c.heading_deg) > tol:
            return False
        return True

    def _all_modules_centered(self, exact: bool = False) -> bool:
        """Tested on the commanded target, not the measured angle -- exactly as
        the reference does. A module that cannot quite reach zero (encoder
        trim, a stiff joint, a driver still catching up) must not be able to
        leave the rover stuck in a sweep that never ends.

        centered_tolerance_deg decides whether a sweep is worth STARTING; a
        sweep already under way runs until the target is actually zero. Ending
        it on the tolerance instead would park the wheels up to that many
        degrees off straight and leave them there, which is not what "return
        to zero" means to anyone looking at the rover.
        """
        tol = 1e-6 if exact else self.cfg.motion.centered_tolerance_deg
        return all(abs(delta_angle(self.modules[w].target_angle_deg, 0.0)) <= tol
                   for w in WHEELS)

    def _update_centering(self, now: float) -> bool:
        """Decide whether the modules should be sweeping back to straight,
        either because the driver asked or because the rover has been sitting
        still. Returns True while that sweep owns the module targets.

        Once started the sweep LATCHES and runs to completion, so a module
        halfway back to straight is never abandoned partway by a stray tick of
        input noise. Any real command still cancels it.
        """
        m = self.cfg.motion
        c = self.command

        # Braking holds the rover exactly as it is, steering included.
        if c.brake:
            self.idle_since = 0.0
            self.recentering = False
            return False

        if not self._command_is_idle():
            self.idle_since = 0.0
            self.recentering = False
            return False

        # An explicit recentre, or one already under way, runs to completion --
        # all the way to zero, not merely to within tolerance.
        if self.recentering:
            self.recentering = not self._all_modules_centered(exact=True)
            self.centered = not self.recentering
            return self.recentering

        # Spin's rest pose is the spin pattern, not straight: sweeping it back
        # to zero would only have it re-aim, and round again.
        if c.mode in ("spin", "spot") and self.spin_parked:
            self.idle_since = 0.0
            return False

        if m.idle_center_delay_s <= 0.0:
            return False

        if self.idle_since <= 0.0:
            self.idle_since = now
        if now - self.idle_since < m.idle_center_delay_s:
            return False

        if self._all_modules_centered():
            self.centered = True
            return False

        # Latch it, so the sweep is not restarted from scratch every tick.
        self.recentering = True
        self.centered = False
        return True

    def _solve_targets(self, dt: float, expired: bool) -> Dict[str, ModuleTarget]:
        cfg = self.cfg
        now = time.monotonic()
        self._slew_twist(dt, expired)

        # Manual jog commands an angle outright, so the centring sweep must
        # never get a chance to pull it back to straight.
        mode = self.command.mode
        if mode == "manual":
            self.recentering = False
            self.idle_since = 0.0
            out = {}
            for w in WHEELS:
                lo, hi = cfg.steer_range(w)
                out[w] = ModuleTarget(_clamp(self.manual_steer[w], lo, hi),
                                      0.0, steerable=False)
            return out

        if self._update_centering(now):
            return solve_centered()

        ceiling = min(self._speed_limits()[0], max_wheel_speed_ms(cfg))
        s = self.smoothed
        vx, vy, omega = self.drive_twist()
        cmd = {
            "vx": vx, "vy": vy, "omega": omega,
            "speed": s["speed"],
            # Ackermann's solver wants the steering-wheel position normalised,
            # because ackermann_max_steer_deg is what scales it.
            "steer_deg": (self.command.steer_deg
                          / max(cfg.geometry.ackermann_max_steer_deg, 1e-3)),
            "heading_deg": self.command.heading_deg,
            "rear_ratio": (None if self.command.rear_ratio < 0
                           else self.command.rear_ratio),
        }
        # What a module holds when the command dies away must be the angle it
        # was actually COMMANDED to, not the raw direction the solver last
        # produced.
        #
        # Those two differ whenever a module is mirrored. Driving backwards the
        # direction is 180 deg while the module is commanded to 0 and the wheel
        # runs in reverse; yawing right, the outer modules sit near -130 deg
        # while being commanded to +50. Feeding the raw direction back as a
        # held ANGLE -- which by definition is never mirrored -- clamps it to
        # the travel limit, and the module swings to +-90 before the centring
        # sweep drags it back. That is the overshoot.
        held = {w: ModuleTarget(self.modules[w].target_angle_deg, 0.0, False)
                for w in WHEELS}

        # Aim first, drive afterwards, as Ackermann and crab already do: a
        # yaw input with nothing translating, or spin mode at rest, steers the
        # modules into place with the wheels stopped.
        thr = max(cfg.motion.steer_hold_threshold_ms, 1e-4)
        if mode == "swerve":
            v = math.hypot(s["vx"], s["vy"])
            if v > thr:
                self.swerve_aim_dir = (s["vx"] / v, s["vy"] / v)
            elif abs(s["omega"]) > thr:
                return swerve_arc_aim(cfg, *self.swerve_aim_dir, s["omega"],
                                      self._speed_limits()[2], held)
            elif self._command_is_idle():
                self.swerve_aim_dir = (1.0, 0.0)
        elif mode in ("spin", "spot"):
            if abs(s["omega"]) > thr:
                self.spin_parked = True
            elif self.spin_parked and not self.command.brake:
                return spin_pose(cfg)

        targets = solve(cfg, mode, cmd, ceiling, held)
        return desaturate_rpm(cfg, targets)

    # --- module level -------------------------------------------------------
    def _resolve_into_range(self, wheel: str, angle_deg: float,
                            speed_ms: float) -> Tuple[float, float]:
        """Map a travel DIRECTION onto what the module can actually reach.

        Of the two ways to express a direction -- steer to it and drive forward,
        or steer to its mirror and drive backward -- usually only one is
        mechanically possible, which makes this a forced mapping rather than a
        choice. That is what keeps an identical crab command identical on all
        four modules and the spin pattern symmetric, and it means the target can
        never jump 180 degrees: the long way round is not reachable, so it is
        never commanded.

        Where both are legal the module keeps whichever it is already using,
        with hysteresis_deg of overlap, so a direction resting on the limit
        cannot chatter between the two every tick.
        """
        cfg = self.cfg
        mod = self.modules[wheel]
        lo, hi = cfg.steer_range(wheel)
        direct = wrap180(angle_deg)
        if not cfg.steer.allow_mirror:
            mod.mirrored = False
            return _clamp(direct, lo, hi), speed_ms

        mirror = wrap180(angle_deg + 180.0)
        hyst = max(0.0, float(cfg.steer.hysteresis_deg))
        # The representation currently in use is allowed a little past the
        # mechanical limit before it has to give way.
        d_pad = 0.0 if mod.mirrored else hyst
        m_pad = hyst if mod.mirrored else 0.0
        direct_legal = (lo - d_pad) <= direct <= (hi + d_pad)
        mirror_legal = (lo - m_pad) <= mirror <= (hi + m_pad)

        if direct_legal and mirror_legal:
            # Both reachable, so take whichever needs less steering. This is the
            # case that matters for crab: a sideways command sits exactly on the
            # +-90 limit, where steering to +90 and driving forward and steering
            # to -90 and driving backward describe the same motion. Reversing
            # left to right is then a wheel reversal with the module left where
            # it is, instead of a 180 degree sweep across the whole range.
            to_direct = abs(delta_angle(mod.target_angle_deg, direct))
            to_mirror = abs(delta_angle(mod.target_angle_deg, mirror))
            use_mirror = (to_mirror <= to_direct + hyst) if mod.mirrored \
                else (to_mirror + hyst < to_direct)
        elif mirror_legal:
            use_mirror = True
        elif direct_legal:
            use_mirror = False
        else:
            # Neither fits, which needs a range narrower than 90 degrees.
            # Take the nearer edge.
            use_mirror = abs(mirror) < abs(direct)

        mod.mirrored = use_mirror
        if use_mirror:
            return _clamp(mirror, lo, hi), -speed_ms
        # Past the hold band the joint simply cannot reach the request;
        # clamping leaves a heading error that the cosine gate bleeds out of
        # the wheel speed.
        return _clamp(direct, lo, hi), speed_ms

    def _slew_steer(self, wheel: str, wanted_deg: float, dt: float) -> float:
        """Move a module's steer target like a real actuator: speed capped, and
        so is the rate of change of speed.

        The approach speed is capped at sqrt(2*a*error) -- the fastest it can be
        travelling and still stop on the target -- which is what produces the
        deceleration into the final angle instead of an abrupt stop.
        """
        cfg = self.cfg.steer
        mod = self.modules[wheel]
        lo, hi = self.cfg.steer_range(wheel)
        err = delta_angle(mod.target_angle_deg, wanted_deg)

        if cfg.accel_deg_s2 <= 0.0:
            cap = cfg.max_rate_deg_s * dt if cfg.max_rate_deg_s > 0 else abs(err)
            step = _clamp(err, -cap, cap)
            mod.steer_rate_deg_s = step / max(dt, 1e-5)
            return _clamp(mod.target_angle_deg + step, lo, hi)

        a = cfg.accel_deg_s2
        # Fastest we can be travelling and still stop ON the target, given that
        # the rate is only revised once per tick.
        #
        # The textbook sqrt(2*a*e) is the CONTINUOUS answer and it is optimistic
        # by half a tick of acceleration. Following it, the target arrives at
        # its destination still moving -- at this chassis's numbers, ~70 deg/s
        # -- and then stops dead in a single tick. A real steering motor, which
        # is always a tick or two behind the position commands, answers that
        # step change by carrying on past zero: the overshoot you can see on the
        # wheel. Solving the discrete case instead (one tick at constant rate,
        # then brake) lands it at a few deg/s, which the motor can absorb.
        stoppable = (math.sqrt(a * a * dt * dt + 8.0 * a * abs(err)) - a * dt) / 2.0
        top = cfg.max_rate_deg_s if cfg.max_rate_deg_s > 0 else float("inf")
        wanted_rate = math.copysign(min(top, stoppable), err) if err else 0.0
        rate = move_towards(mod.steer_rate_deg_s, wanted_rate, a * dt)
        # Braking wins over the acceleration limit: if the rate is still above
        # the curve while closing on the target, we are already committed to
        # sailing past it, so give up the smooth ramp rather than the landing.
        if err and rate * err > 0 and abs(rate) > stoppable:
            rate = math.copysign(stoppable, err)
        mod.steer_rate_deg_s = rate
        step = rate * dt
        if abs(step) >= abs(err):
            # Land exactly on the target rather than oscillating around it.
            step = err
            mod.steer_rate_deg_s = err / max(dt, 1e-5)
        return _clamp(mod.target_angle_deg + step, lo, hi)

    def _commit(self, targets: Dict[str, ModuleTarget], dt: float, expired: bool):
        """Turn this tick's angles and speeds into CAN frames."""
        cfg = self.cfg
        gate = cfg.motion.align_gate

        worst_err = 0.0
        resolved: Dict[str, Tuple[float, float, float]] = {}
        for w in WHEELS:
            tgt = targets[w]
            mod = self.modules[w]
            if tgt.steerable:
                angle, speed = self._resolve_into_range(w, tgt.angle_deg,
                                                        tgt.speed_ms)
            else:
                # Ackermann, crab, differential and the centering sweep command
                # a real angle, never a direction, so they are never mirrored.
                mod.mirrored = False
                lo, hi = cfg.steer_range(w)
                angle, speed = _clamp(wrap180(tgt.angle_deg), lo, hi), tgt.speed_ms

            angle = self._slew_steer(w, angle, dt)
            mod.target_angle_deg = angle
            mod.target_speed_ms = speed
            # Record what was actually commanded, not what was asked for, so
            # anything reading this back sees a real in-range module angle.
            self.targets[w] = ModuleTarget(angle, speed, tgt.steerable)

            err = delta_angle(self.steer[w].angle_deg, angle)
            worst_err = max(worst_err, abs(err))
            # Scale drive with how far the module still has to turn, so a wheel
            # never hauls the rover sideways while its module is mid-sweep.
            mod.alignment = max(math.cos(math.radians(err)), 0.0)
            resolved[w] = (angle, speed, mod.alignment)

        self.steer_ready = worst_err <= cfg.safety.steer_ready_deg
        hard_ok = self.steer_ready or gate in ("cosine", "none")
        allow_drive = hard_ok and not expired and not self.command.brake
        self._update_brake_latch(bool(self.command.brake))

        for w in WHEELS:
            angle, speed, align = resolved[w]
            self.steer[w].target_angle_deg = angle
            if self._should_transmit("steer", w, angle,
                                     cfg.can.tx_deadband_deg):
                self._send_steer(w, self.proto.enc_pos_abs_counts(
                    self._deg_to_counts(w, angle)))

            if gate in ("cosine", "both"):
                speed *= align
            self.modules[w].commanded_speed_ms = speed if allow_drive else 0.0
            self._send_drive_command(w, speed if allow_drive else 0.0,
                                     braking=self.command.brake)

    def _update_brake_latch(self, braking: bool):
        """Send the CAN brake command on the edge only.

        A holding brake is a latch, not a setpoint: re-sending "brake on" at
        the control rate is pointless traffic, and re-sending "brake off" would
        fight the speed frames that follow it in the same tick.
        """
        if braking == self._brake_latched:
            return
        if self.cfg.drive.brake_mode == "can_brake":
            for w in WHEELS:
                self._send_drive(w, self.proto.enc_brake(braking))
        self._brake_latched = braking

    def _send_drive_command(self, wheel: str, speed_ms: float, braking: bool):
        """One drive frame. Honours brake_mode, the per-wheel speed scale, the
        rpm ceiling and the mounting sign."""
        cfg = self.cfg
        if braking:
            mode = cfg.drive.brake_mode
            if mode == "can_brake":
                # The brake frame went out on the edge; nothing more to send.
                self.drive[wheel].target_rpm = 0.0
                return
            if mode == "disable":
                self._send_drive(wheel, Protocol.read(self.proto.disable))
                self.drive[wheel].target_rpm = 0.0
                return

        lim = cfg.drive.limits.max_speed_rpm
        rpm = ms_to_rpm(cfg, wheel, speed_ms) * float(
            cfg.drive.speed_scale.get(wheel, 1.0) or 1.0)
        rpm = _clamp(rpm, -lim, lim)
        self.drive[wheel].target_rpm = rpm
        if self._should_transmit("drive", wheel, rpm, cfg.can.tx_deadband_rpm):
            out = -rpm if cfg.drive.invert.get(wheel) else rpm
            self._send_drive(wheel, self.proto.enc_speed_rpm(out))

    # --------------------------------------------------------- test bench --
    def _test_step(self, now: float, dt: float):
        """Per-wheel bench. Only the armed wheels are driven; every other module
        holds its last steering target with its drive at zero, so a single wheel
        can be exercised without the rest of the rover moving."""
        cfg = self.cfg
        t = self.test
        steer_armed = set(t.steer_armed())
        drive_armed = set(t.drive_armed())
        self._run_routine(now)

        for w in WHEELS:
            mod = self.modules[w]
            lo, hi = cfg.steer_range(w)

            if w in steer_armed:
                wanted = _clamp(float(t.angle.get(w, 0.0)), lo, hi)
            else:
                wanted = mod.target_angle_deg
            angle = self._slew_steer(w, wanted, dt)
            mod.mirrored = False
            mod.target_angle_deg = angle
            self.steer[w].target_angle_deg = angle
            err = delta_angle(self.steer[w].angle_deg, angle)
            mod.alignment = max(math.cos(math.radians(err)), 0.0)
            if self._should_transmit("steer", w, angle,
                                     cfg.can.tx_deadband_deg):
                self._send_steer(w, self.proto.enc_pos_abs_counts(
                    self._deg_to_counts(w, angle)))

            live = (w in drive_armed and not self.watchdog_tripped
                    and not self.command.brake and t.drive_mode != "off")
            if live and t.drive_mode == "torque":
                lim = min(cfg.drive.limits.max_iq_A, cfg.drive.limits.peak_iq_A)
                amps = _clamp(float(t.iq.get(w, 0.0)), -lim, lim)
                self.drive[w].target_iq_A = amps
                self.drive[w].target_rpm = 0.0
                mod.commanded_speed_ms = 0.0
                out = -amps if cfg.drive.invert.get(w) else amps
                self._send_drive(w, self.proto.enc_torque_A(out))
            elif live:
                lim = cfg.drive.limits.max_speed_rpm
                rpm = _clamp(float(t.rpm.get(w, 0.0)), -lim, lim)
                self.drive[w].target_rpm = rpm
                self.drive[w].target_iq_A = 0.0
                mod.commanded_speed_ms = rpm_to_ms(cfg, w, rpm)
                if self._should_transmit("drive", w, rpm,
                                         cfg.can.tx_deadband_rpm):
                    out = -rpm if cfg.drive.invert.get(w) else rpm
                    self._send_drive(w, self.proto.enc_speed_rpm(out))
            else:
                self.drive[w].target_rpm = 0.0
                self.drive[w].target_iq_A = 0.0
                mod.commanded_speed_ms = 0.0
                if self._should_transmit("drive", w, 0.0,
                                         cfg.can.tx_deadband_rpm):
                    self._send_drive(w, self.proto.enc_speed_rpm(0.0))

        self.targets = {w: ModuleTarget(self.modules[w].target_angle_deg,
                                        self.modules[w].commanded_speed_ms,
                                        False) for w in WHEELS}
        self.steer_ready = all(
            abs(delta_angle(self.steer[w].angle_deg,
                            self.modules[w].target_angle_deg))
            <= cfg.safety.steer_ready_deg for w in WHEELS)

    def _run_routine(self, now: float):
        """Drive the bench setpoints from a canned routine, so a test is
        repeatable and identical on every wheel."""
        t = self.test
        if not t.routine:
            return
        period = max(0.2, float(t.period_s))
        elapsed = now - t.started
        cycle = int(elapsed // period)
        if t.cycles > 0 and cycle >= t.cycles:
            self.stop_routine("routine finished")
            return
        t.cycles_done = cycle
        phase = (elapsed % period) / period          # 0..1 within this cycle

        # A steer routine drives the steer-armed wheels, a drive routine the
        # drive-armed ones, so arming is the single thing that decides what
        # moves -- there is no second, hidden selection.
        targets = t.steer_armed() if t.routine.startswith("steer") \
            else t.drive_armed()
        for w in targets:
            if t.routine == "steer_sweep":
                # Triangle wave: -A -> +A -> -A, so the module sweeps at a
                # constant rate and the encoder trace is easy to read.
                tri = 1.0 - abs(2.0 * phase - 1.0)   # 0..1..0
                t.angle[w] = (tri * 2.0 - 1.0) * t.amplitude_deg
            elif t.routine == "steer_step":
                t.angle[w] = t.amplitude_deg if phase < 0.5 else -t.amplitude_deg
            elif t.routine == "drive_ramp":
                tri = 1.0 - abs(2.0 * phase - 1.0)
                t.rpm[w] = tri * t.target_rpm
            elif t.routine == "drive_pulse":
                if phase < 0.35:
                    t.rpm[w] = t.target_rpm
                elif phase < 0.5:
                    t.rpm[w] = 0.0
                elif phase < 0.85:
                    t.rpm[w] = -t.target_rpm
                else:
                    t.rpm[w] = 0.0
        # A running routine is its own command source, so it feeds the watchdog.
        self.command.stamp = now

    # ---------------------------------------------------------- poll loop --
    def _poll_loop(self):
        while not self._stop.is_set():
            seq = [self.steer[w] for w in WHEELS] + [self.drive[w] for w in WHEELS]
            hz = max(0.2, float(self.cfg.can.poll_hz))
            period = 1.0 / (hz * len(seq))
            st = seq[self._poll_i % len(seq)]
            self._poll_i += 1
            self._send(st.can_id, Protocol.read(self._poll_code()))
            now = time.monotonic()
            limit = max(0.2, float(self.cfg.can.offline_after_s))
            for m in seq:
                if m.last_rx and now - m.last_rx > limit:
                    m.online = False
            time.sleep(period)

    def _poll_code(self) -> int:
        p = self.proto
        return {"status": p.read_status, "fast": p.read_fast,
                "angle": p.read_angle}.get(self.cfg.can.poll_command, p.read_status)

    # -------------------------------------------------------------- verbs --
    def set_scale(self, value: float) -> float:
        """Set the one command scale every input shares. Returns what it became.

        Unlike a drive command this is NOT refused while the handset is
        driving: the scale is a setting, not a command, and locking the GUI out
        of it would mean the percentage on screen could no longer be trusted to
        be the one in force.
        """
        v = _clamp(_num(value, self.scale), 0.1, 1.0)
        self.scale = round(v * 10) / 10
        return self.scale

    def set_command(self, patch: dict, source: str = "gui"):
        """Apply a drive command.

        While the handset is in control it is the only thing that drives: the
        GUI keeps sending its command every tick whether or not anyone is
        touching it, and a resting slider arriving between two RC frames would
        chop the rover's speed in half at 20 Hz. Everything else the GUI can do
        -- mode, enable, E-STOP, the bench -- goes through its own endpoints
        and still works with the handset live.
        """
        if source != "rc" and self.rc_driving:
            return
        with self._lock:
            c = self.command
            mode = patch.get("mode")
            if mode in VALID_MODES:
                c.mode = mode
            sf = self.cfg.safety
            g = patch.get
            c.vx = _clamp(_num(g("vx", c.vx)), -sf.max_body_speed_ms, sf.max_body_speed_ms)
            c.vy = _clamp(_num(g("vy", c.vy)), -sf.max_body_speed_ms, sf.max_body_speed_ms)
            c.omega = _clamp(_num(g("omega", c.omega)),
                             -sf.max_body_omega_rads, sf.max_body_omega_rads)
            c.speed = _clamp(_num(g("speed", c.speed)),
                             -sf.max_body_speed_ms, sf.max_body_speed_ms)
            cap = self.cfg.geometry.ackermann_max_steer_deg
            c.steer_deg = _clamp(_num(g("steer_deg", c.steer_deg)), -cap, cap)
            # Snapped, not just clamped: the crab heading is quantised to
            # motion.crab_snap_deg, and storing the raw value would leave the
            # GUI showing 37 degrees while the rover drove at 0.
            c.heading_deg = snap_crab_heading(
                self.cfg, _num(g("heading_deg", c.heading_deg)))
            rr = _num(g("rear_ratio", c.rear_ratio))
            c.rear_ratio = -1.0 if rr < 0 else _clamp(rr, 0.0, 1.0)
            c.boost = bool(g("boost", c.boost))
            c.brake = bool(g("brake", c.brake))
            c.stamp = time.monotonic()

    # ------------------------------------------------------------------ rc --
    def rc_wanted(self) -> bool:
        """Whether RC is switched on at all. Separate from whether it is
        currently delivering, so the GUI can say "enabled but no signal"."""
        return bool(self.cfg.rc.enabled
                    and (self.cfg.bindings or {}).get("rc_enabled", True))

    def _on_rc_frame(self, chans: List[Optional[int]], now: float):
        """Called by the reader thread the moment a frame lands."""
        if not self.rc_wanted():
            if self.rc_driving:
                self._rc_release("RC input switched off")
            return
        if not self.rc_driving:
            self.rc_driving = True
            self.rc_map.reset()
            self.emit("info", "RC in control -- the handset is driving")
        self.rc_map.update(chans, now)

    def _rc_release(self, why: str):
        """Hand control back, and put the command down on the way out.

        Leaving the last RC command in place would mean a radio that died
        mid-corner keeps that corner until the watchdog notices -- which is up
        to safety.watchdog_ms of driving nobody asked for.
        """
        self.rc_driving = False
        self.rc_map.reset()
        with self._lock:
            c = self.command
            c.vx = c.vy = c.omega = c.speed = 0.0
            c.boost = c.brake = False
            c.stamp = time.monotonic()
        self.emit("warn", f"RC released control: {why}")

    def _rc_supervise(self):
        """Watch for the handset going away. The reader thread cannot do this:
        when the packets stop, so does it."""
        if not self.rc_driving:
            return
        if not self.rc_wanted():
            self._rc_release("RC input switched off")
        elif not self.rc.fresh(self.cfg.rc.stale_ms):
            self._rc_release("no RC frames")

    def _fresh_command(self, mode: str) -> Command:
        """A zeroed command for `mode`. Crab starts at its sideways heading, so
        entering crab turns the modules for a strafe at once, wheels stopped."""
        c = Command(mode=mode)
        if mode == "crab":
            c.heading_deg = snap_crab_heading(self.cfg, CRAB_ENTRY_HEADING_DEG)
        return c

    def set_mode(self, mode: str):
        with self._lock:
            keep_mode = mode
            self.command = self._fresh_command(keep_mode)
            self.smoothed = {k: 0.0 for k in self.smoothed}
            self.recentering = False
            self.idle_since = 0.0
            self.swerve_aim_dir = (1.0, 0.0)
            self.spin_parked = mode in ("spin", "spot")
            if mode != "test":
                self.stop_routine()
            self.emit("info", f"mode -> {mode}")

    def set_manual_steer(self, wheel: str, angle_deg: float):
        lo, hi = self.cfg.steer_range(wheel)
        with self._lock:
            self.manual_steer[wheel] = _clamp(_num(angle_deg), lo, hi)
            self.command.stamp = time.monotonic()

    def _homed_enough(self) -> bool:
        """Whether the steering may be treated as homed.

        Either it was homed explicitly this session, or every steering motor
        is answering with a position and safety.trust_driver_home says the
        zero in the driver's flash is the authority. The second case is what
        makes a power-up plug-and-play: nothing moves, nothing is rewritten,
        the rover simply believes the encoders it can already read.

        Neither counts for a wheel with an un-acknowledged homing-affecting
        fault (_needs_rehome_ack): a fault seen after the rover was last homed
        means the zero it is reporting now might not be the zero it was homed
        to, and that has to be a decision the operator makes -- re-home, or
        explicitly accept the risk -- not something the software quietly
        keeps trusting because the answer happened to be True a moment ago.
        """
        if self._needs_rehome_ack:
            return False
        if self.homed:
            return True
        if not self.cfg.safety.trust_driver_home:
            return False
        return all(self.steer[w].online and self.steer[w].rx_count
                   for w in WHEELS)

    def enable(self, on: bool) -> bool:
        with self._lock:
            if on and self.estop:
                self.emit("warn", "enable refused: E-STOP is latched")
                return False
            if on and not self.connected:
                self.emit("warn", "enable refused: bus is not connected")
                return False
            if on and self.cfg.safety.require_home and not self._homed_enough():
                if self._needs_rehome_ack:
                    self.emit(
                        "warn",
                        "enable refused: "
                        f"{'/'.join(sorted(self._needs_rehome_ack))} faulted "
                        "since the last home and their zero is not trusted -- "
                        "Set Home (align first) or acknowledge the drift")
                else:
                    missing = [w for w in WHEELS if not self.steer[w].rx_count]
                    self.emit("warn",
                              "enable refused: steering not homed yet"
                              + (f" -- no position yet from {'/'.join(missing)}"
                                 if missing else ""))
                return False
            if on:
                # Arm from where the wheels actually are. Without this, Enable
                # after a power cut commands whatever angle was last requested
                # before the cut.
                for w in WHEELS:
                    if self.steer[w].rx_count:
                        self._resync_steer(w, "arming")
            self.enabled = bool(on)
            self.command = self._fresh_command(self.command.mode)
            self.smoothed = {k: 0.0 for k in self.smoothed}
            if not on:
                self.stop_routine()
            self.emit("info", "ENABLED" if on else "disabled")
            return True

    def _estop_locked(self, reason: str = ""):
        self.estop = True
        self.enabled = False
        self.stop_routine()
        for w in WHEELS:
            self._send_drive(w, Protocol.read(self.proto.disable))
            self._send_steer(w, Protocol.read(self.proto.disable))
        tail = f" ({reason})" if reason else ""
        self.emit("error", f"E-STOP -- all motors free{tail}")

    def trigger_estop(self, reason: str = ""):
        with self._lock:
            self._estop_locked(reason)

    def clear_estop(self):
        with self._lock:
            self.estop = False
            self.emit("info", "E-STOP cleared (still disabled -- press Enable)")

    def clear_faults(self):
        for w in WHEELS:
            self._send_steer(w, Protocol.read(self.proto.clear_faults))
            time.sleep(0.005)
            self._send_drive(w, Protocol.read(self.proto.clear_faults))
            time.sleep(0.005)
        self.emit("info", "fault clear sent to all 8")

    def set_home(self, wheels: Optional[Tuple[str, ...]] = None) -> dict:
        """Set-home (0xB1) on the steering motors: whatever position the wheels
        are in right now becomes 0 deg. The driver stores this in flash, so it
        survives a power cycle -- align the wheels mechanically first."""
        targets = tuple(wheels) if wheels else WHEELS
        with self._lock:
            was_enabled = self.enabled
            self.enabled = False
        for w in targets:
            self._send_steer(w, Protocol.read(self.proto.disable))
        time.sleep(0.05)
        for w in targets:
            self._send_steer(w, Protocol.read(self.proto.set_home))
            time.sleep(0.06)      # set-home can take ~35 ms with a second encoder
        with self._lock:
            for w in targets:
                self.steer[w].angle_deg = 0.0
                self.steer[w].raw_counts = 0
                self.steer[w].target_angle_deg = 0.0
                self.manual_steer[w] = 0.0
                self.test.angle[w] = 0.0
                self.modules[w] = ModuleState()
                self.targets[w] = ModuleTarget(0.0, 0.0, False)
                # This wheel just got a fresh, deliberate zero: whatever fault
                # made its old one suspect no longer applies to it.
                self._needs_rehome_ack.discard(w)
            if set(targets) == set(WHEELS):
                self.homed = True
        self.emit("info", f"homed {'/'.join(targets)}: current position is now 0 deg")
        if was_enabled:
            self.emit("warn", "rover was disabled to home -- press Enable to resume")
        return {"homed": self.homed, "wheels": list(targets),
               "needs_rehome_ack": sorted(self._needs_rehome_ack)}

    def acknowledge_drift(self, wheels: Optional[Tuple[str, ...]] = None) -> dict:
        """Accept a wheel's current zero without re-homing it.

        The deliberate escape hatch: after a kill-switch fault the wheel's
        position is flagged untrusted (_needs_rehome_ack) and Enable is
        refused until either this is called or Set Home is run for it. Use
        this when the wheel is visibly fine and re-homing is not worth the
        trip out to the rover -- it is a decision, not a default, so it is
        never taken automatically.
        """
        targets = tuple(wheels) if wheels else tuple(self._needs_rehome_ack)
        with self._lock:
            cleared = [w for w in targets if w in self._needs_rehome_ack]
            self._needs_rehome_ack -= set(targets)
        if cleared:
            self.emit("warn",
                      f"drift acknowledged without re-homing: {'/'.join(cleared)}"
                      " -- their zero may be off by whatever the fault moved "
                      "them. Re-home when convenient.")
        return {"needs_rehome_ack": sorted(self._needs_rehome_ack),
               "cleared": cleared}

    def go_home(self, wheels: Optional[Tuple[str, ...]] = None):
        """Drive each steering axis back to its stored home by the short way."""
        targets = tuple(wheels) if wheels else WHEELS
        for w in targets:
            self._send_steer(w, Protocol.read(self.proto.go_home))
        with self._lock:
            for w in targets:
                self.manual_steer[w] = 0.0
                self.test.angle[w] = 0.0
                self.modules[w].target_angle_deg = 0.0
                self.modules[w].steer_rate_deg_s = 0.0
                self.modules[w].mirrored = False
                self.targets[w] = ModuleTarget(0.0, 0.0, False)
        self.emit("info", f"steering -> home ({'/'.join(targets)})")

    def recenter(self):
        """Ask the modules to sweep back to straight.

        The move runs through the same rate limiter as any other steer command,
        so the wheels turn back at a believable speed. This is deliberately NOT
        the driver's go-home command: that one snaps the axis back at whatever
        rate the driver feels like, bypassing the slew entirely.
        """
        with self._lock:
            self.recentering = True
            self.idle_since = 0.0
            self.spin_parked = False
            self.smoothed = {k: 0.0 for k in self.smoothed}
            c = self.command
            c.vx = c.vy = c.omega = c.speed = 0.0
            c.steer_deg = c.heading_deg = 0.0
            c.stamp = time.monotonic()
            for w in WHEELS:
                self.manual_steer[w] = 0.0
            self.emit("info", "recentring modules (rate-limited sweep to 0 deg)")

    def read_motor_info(self):
        for w in WHEELS:
            self._send_steer(w, Protocol.read(self.proto.read_motor_info))
            self._send_drive(w, Protocol.read(self.proto.read_motor_info))
            time.sleep(0.01)

    def read_gains(self):
        for cmd in self.proto.gain_codes:
            for w in WHEELS:
                self._send_steer(w, Protocol.read(cmd))
                self._send_drive(w, Protocol.read(cmd))
                time.sleep(0.008)

    def capture_gains(self, group: Optional[str] = None,
                      timeout_s: float = 0.35) -> dict:
        """Adopt whatever Kp/Ki the driver reports right now as the new
        default, for any gain this config has never explicitly set.

        A 0xB1 home offset is the only thing these drivers persist across a
        full power loss; every PID gain and current/speed limit is volatile,
        and this server re-pushes them on every connect (push_all_params) --
        but only for a field the operator actually set. A field still at its
        unset default of 0 is left however the driver came back, and after a
        hard power cycle that can be a much stiffer firmware default than
        whatever it was tuned to before the kill switch went off. That is
        "the motors are jerky and hard after the kill switch": nothing pushed
        anything to soften them back down, because there was nothing to push.

        Capturing turns that gap into something real to restore on every
        later reconnect. It never touches a gain that already has a non-zero
        value -- this only ever fills what was never set, not what was.
        """
        groups = ("steer", "drive") if group is None else (group,)
        p = self.proto
        codes = {"pos_kp": p.pos_kp, "pos_ki": p.pos_ki,
                 "spd_kp": p.spd_kp, "spd_ki": p.spd_ki}

        for g in groups:
            gc = self.cfg.steer if g == "steer" else self.cfg.drive
            for cmd in codes.values():
                for w in WHEELS:
                    self._send(gc.ids[w], Protocol.read(cmd))
                    time.sleep(0.004)

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            time.sleep(0.03)

        captured = {}
        with self._lock:
            for g in groups:
                gc = self.cfg.steer if g == "steer" else self.cfg.drive
                lim = gc.limits
                for name, cmd in codes.items():
                    if getattr(lim, name) > 0:
                        continue   # explicit value already set -- never overwrite
                    for w in WHEELS:
                        info = self.motor_info.get(gc.ids[w])
                        val = info.get(f"gain_{cmd:02X}") if info else None
                        if val:
                            setattr(lim, name, float(val))
                            captured[f"{g}.{name}"] = round(float(val), 5)
                            break

        if captured:
            self.mark_config_dirty()
            self.emit("info", f"captured driver gains as the new defaults: "
                              f"{captured}")
        return captured

    def motor_action(self, group: str, wheel: str, action: str) -> dict:
        """One verb, aimed at a single motor. This is what makes per-wheel
        bring-up possible: disable one drive, clear one fault, home one module,
        re-read one driver's parameters."""
        if group not in ("steer", "drive") or wheel not in WHEELS:
            raise ValueError("group must be steer|drive and wheel one of "
                             f"{WHEELS}")
        p = self.proto
        send = self._send_steer if group == "steer" else self._send_drive
        if action == "disable":
            send(wheel, Protocol.read(p.disable))
        elif action == "clear_faults":
            send(wheel, Protocol.read(p.clear_faults))
        elif action == "stop":
            send(wheel, p.enc_speed_rpm(0.0))
        elif action == "brake_on":
            send(wheel, p.enc_brake(True))
        elif action == "brake_off":
            send(wheel, p.enc_brake(False))
        elif action == "set_home":
            if group != "steer":
                raise ValueError("set_home applies to steering motors only")
            return self.set_home((wheel,))
        elif action == "go_home":
            if group != "steer":
                raise ValueError("go_home applies to steering motors only")
            self.go_home((wheel,))
            return {"ok": True}
        elif action == "read":
            for cmd in (p.read_status, p.read_angle, p.read_speed,
                        p.read_motor_info, p.read_version):
                send(wheel, Protocol.read(cmd))
                time.sleep(0.008)
        elif action == "push_params":
            self.push_motor_params(group, wheel)
        elif action == "reset":
            send(wheel, p.enc_reset())
        else:
            raise ValueError(f"unknown action {action!r}")
        self.emit("info", f"{group} {wheel}: {action}")
        return {"ok": True}

    # ------------------------------------------------------------ tuning ---
    def push_motor_params(self, group: str, wheel: str):
        """Re-send every volatile driver parameter to ONE device id."""
        gc = self.cfg.steer if group == "steer" else self.cfg.drive
        lim = gc.limits
        p = self.proto
        cid = gc.ids[wheel]
        self._send(cid, p.enc_max_iq(min(lim.max_iq_A, lim.peak_iq_A)))
        time.sleep(0.004)
        self._send(cid, p.enc_max_speed_pos(lim.pos_max_speed_rpm))
        time.sleep(0.004)
        self._send(cid, p.enc_accel(lim.accel_rpm_s))
        time.sleep(0.004)
        if lim.iq_ramp_A_s and lim.iq_ramp_A_s > 0:
            self._send(cid, p.enc_iq_ramp(lim.iq_ramp_A_s))
            time.sleep(0.004)
        for cmd, val in ((p.pos_kp, lim.pos_kp), (p.pos_ki, lim.pos_ki),
                         (p.spd_kp, lim.spd_kp), (p.spd_ki, lim.spd_ki)):
            if val and val > 0:      # 0 means "keep whatever the driver has"
                self._send(cid, Protocol.enc_gain(cmd, val))
                time.sleep(0.004)

    def push_group_params(self, group: str):
        gc = self.cfg.steer if group == "steer" else self.cfg.drive
        for w in WHEELS:
            self.push_motor_params(group, w)
        self.emit("info", f"{group}: parameters pushed to ids "
                          f"{[gc.ids[w] for w in WHEELS]}")

    def push_all_params(self):
        self.push_group_params("steer")
        self.push_group_params("drive")

    # --------------------------------------------------------- test bench --
    def set_test(self, patch: dict) -> dict:
        """Update the bench setpoints. Also feeds the watchdog, so holding a
        wheel at a speed from the GUI keeps it there."""
        with self._lock:
            t = self.test
            wheel = str(patch.get("wheel", patch.get("selected", ""))).upper()
            if wheel in WHEELS:
                t.selected = wheel
            target = wheel if wheel in WHEELS else t.selected

            if patch.get("drive_mode") in ("speed", "torque", "off"):
                t.drive_mode = patch["drive_mode"]

            # Every per-wheel field takes either a {wheel: value} map (what the
            # GUI sends) or a bare value, which applies to the named wheel --
            # so a one-liner from curl still works.
            def spread(key, store, cast):
                if key not in patch or patch[key] is None:
                    return
                val = patch[key]
                if isinstance(val, dict):
                    for w, v in val.items():
                        if w.upper() in WHEELS:
                            store[w.upper()] = cast(v)
                else:
                    store[target] = cast(val)

            spread("angle", t.angle, _num)
            spread("rpm", t.rpm, _num)
            spread("iq", t.iq, _num)
            spread("steer_on", t.steer_on, bool)
            spread("drive_on", t.drive_on, bool)
            if patch.get("all_wheels"):
                for w in WHEELS:
                    t.angle[w] = t.angle[target]
                    t.rpm[w] = t.rpm[target]
                    t.iq[w] = t.iq[target]

            for key in ("amplitude_deg", "target_rpm", "period_s"):
                if key in patch:
                    setattr(t, key, _num(patch[key]))
            if "cycles" in patch:
                t.cycles = int(_num(patch["cycles"]))
            self.command.stamp = time.monotonic()
            return t.as_dict()

    def start_routine(self, kind: str, patch: Optional[dict] = None) -> dict:
        known = ("steer_sweep", "steer_step", "drive_ramp", "drive_pulse")
        if kind not in known:
            raise ValueError(f"routine must be one of {known}")
        self.set_test(patch or {})
        with self._lock:
            if not self.enabled:
                self.emit("warn", "routine started while disabled -- "
                                  "nothing will move until you press Enable")
            self.command.mode = "test"
            t = self.test
            axis = "steer" if kind.startswith("steer") else "drive"
            targets = t.steer_armed() if axis == "steer" else t.drive_armed()
            if not targets:
                # Nothing armed for this axis: arm the selected wheel rather
                # than starting a routine that silently moves nothing.
                (t.steer_on if axis == "steer" else t.drive_on)[t.selected] = True
                targets = (t.selected,)
            t.routine = kind
            t.started = time.monotonic()
            t.cycles_done = 0
            self.emit("info", f"test routine {kind} on {'/'.join(targets)}")
            return t.as_dict()

    def stop_routine(self, why: str = ""):
        t = self.test
        if not t.routine:
            return
        t.routine = ""
        for w in WHEELS:
            t.rpm[w] = 0.0
            t.iq[w] = 0.0
        if why:
            self.emit("info", f"test routine stopped ({why})")

    def test_stop(self):
        with self._lock:
            self.stop_routine("stopped")
            for w in WHEELS:
                self.test.drive_on[w] = False
                self.test.rpm[w] = 0.0
                self.test.iq[w] = 0.0
            self.command.stamp = time.monotonic()

    # ----------------------------------------------------------- snapshot --
    def snapshot(self) -> dict:
        # Outside the lock: a plain sysfs read, and it must never contend with
        # the control loop for the lock at up to 20 Hz over the websocket.
        tx_qlen = None if self.no_link else can_tx_queue_len(self.cfg.can.channel)
        # Also outside the lock: the RC link keeps its own.
        rc_snap = self.rc.snapshot()
        rc_snap["wanted"] = self.rc_wanted()
        rc_snap["driving"] = self.rc_driving
        rc_snap["scale"] = round(self.rc_map.scale, 2)
        rc_snap["boost"] = self.rc_map.boost
        rc_snap["slow"] = self.rc_map.slow
        rc_snap["manual_wheel"] = WHEELS[self.rc_map.manual_wheel % len(WHEELS)]
        with self._lock:
            cfg = self.cfg
            pos = cfg.wheel_positions()
            wheels = []
            for w in WHEELS:
                s, d, m = self.steer[w], self.drive[w], self.modules[w]
                lo, hi = cfg.steer_range(w)
                wheels.append({
                    "wheel": w,
                    "x": round(pos[w][0], 4), "y": round(pos[w][1], 4),
                    "radius": round(cfg.wheel_radius(w), 4),
                    "range": [round(lo, 1), round(hi, 1)],
                    "mirrored": m.mirrored,
                    "alignment": round(m.alignment, 3),
                    "steer_rate": round(m.steer_rate_deg_s, 1),
                    "cmd_speed_ms": round(m.commanded_speed_ms, 3),
                    "steer": {
                        "id": s.can_id, "online": s.online,
                        "angle": round(s.angle_deg, 2),
                        "target": round(s.target_angle_deg, 2),
                        "error": round(s.target_angle_deg - s.angle_deg, 2),
                        "counts": s.raw_counts,
                        "iq": round(s.iq_A, 2), "volt": round(s.voltage_V, 2),
                        "temp": s.temperature_C,
                        "mode": RUN_MODES.get(s.run_mode, "?"),
                        "faults": s.faults(), "rx": s.rx_count,
                    },
                    "drive": {
                        "id": d.can_id, "online": d.online,
                        "rpm": round(d.speed_rpm, 1),
                        "target_rpm": round(d.target_rpm, 1),
                        "target_iq": round(d.target_iq_A, 2),
                        "speed_ms": round(rpm_to_ms(cfg, w, d.speed_rpm), 3),
                        "iq": round(d.iq_A, 2), "volt": round(d.voltage_V, 2),
                        "temp": d.temperature_C,
                        "mode": RUN_MODES.get(d.run_mode, "?"),
                        "faults": d.faults(), "rx": d.rx_count,
                    },
                })
            return {
                "t": time.time(),
                "connected": self.connected,
                "bus": self.bus_desc,
                "bus_state": self.link_state(),
                "sim": self.sim,
                "backend": self.backend,
                # Everything the ROS 2 view shows: controller_manager,
                # hardware, controllers, joints, telemetry, twist_mux.
                "ros": self.ros.snapshot() if self.ros is not None else None,
                "enabled": self.enabled,
                "estop": self.estop,
                "homed": self._homed_enough(),
                "homed_explicitly": self.homed,
                "needs_rehome_ack": sorted(self._needs_rehome_ack),
                "lost_motors": sorted(self._lost_motors),
                "recovering": self._recovery_in_progress,
                "can_log": self._can_log.status(),
                "steer_ready": self.steer_ready,
                "watchdog_tripped": self.watchdog_tripped,
                "recentering": self.recentering,
                "braking": self.braking,
                "mode": self.command.mode,
                "command": self.command.as_dict(),
                "twist": {k: round(v, 3) for k, v in self.smoothed.items()},
                "test": self.test.as_dict(),
                "wheels": wheels,
                "rx_count": self._rx_count,
                "tx_errors": self._tx_errors,
                "tx_full": getattr(self.bus, "tx_full", 0),
                "tx_dropped": self._tx_dropped,
                "tx_holding": time.monotonic() < self._tx_hold_until,
                # What the config asks for, and what the interface actually
                # has. These are not the same thing -- one-shot lives on the
                # link, not in this process -- and reporting only the first
                # meant the GUI could say "off" about a link still dropping
                # every unacknowledged frame.
                "one_shot": cfg.can.one_shot,
                "one_shot_link": self._link_one_shot,
                "jam_id": self._jam_id,
                "jam_rate": round(self._jam_rate, 1),
                "jam_name": (self._describe_id(self._jam_id)
                             if self._jam_id is not None else ""),
                "rx_rate_by_id": {str(i): round(r, 1)
                                  for i, r in sorted(self._rx_rate_by_id.items())},
                "tx_queue_len": tx_qlen,
                "tx_queue_low": (tx_qlen is not None
                                and tx_qlen < cfg.can.tx_queue_warn_below),
                "tx_queue_target": cfg.can.tx_queue_target,
                "loop_hz": round(self._loop_hz, 1),
                "config_saved_at": round(self._cfg_saved_at, 1),
                "config_path": os.path.basename(self.config_path),
                "autosave": bool(self.cfg.autosave),
                "max_wheel_ms": round(max_wheel_speed_ms(cfg), 3),
                "motor_info": {str(k): v for k, v in self.motor_info.items()},
                # The scale and the boost in force, whoever asserted them. The
                # GUI shows these rather than its own idea of them, so a
                # latched boost switch on the handset is visible on screen
                # instead of only showing up as "the rover feels faster".
                "scale": round(self.scale, 2),
                "boost": bool(self.command.boost),
                "slow": bool(self.rc_map.slow) if self.rc_driving else None,
                "rc": rc_snap,
            }


def _num(v, default: float = 0.0) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    if math.isnan(f) or math.isinf(f):
        return default
    return f
