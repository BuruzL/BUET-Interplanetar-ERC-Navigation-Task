"""HTTP / WebSocket API. The GUI files themselves live in rover/web/."""
from __future__ import annotations

import asyncio
import json
import os
from contextlib import asynccontextmanager
from typing import Optional
from fastapi import FastAPI, HTTPException, Response, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse

from .config import (
    AXIS_ACTIONS,
    HOLD_ACTIONS,
    PRESS_ACTIONS,
    RC_CHANNELS,
    RoverConfig,
    WHEELS,
)
from .state import (
    CYCLE_MODES,
    VALID_MODES,
)
from .controller import (
    Controller,
)

# The GUI is three plain files in rover/web/. They are read on every request,
# not once at start-up, so an edit to the page, the stylesheet or the script
# shows up on the next browser refresh without restarting the server -- and
# the no-store header below stops the browser caching the old copy.
WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


def _web_asset(name: str) -> str:
    with open(os.path.join(WEB_DIR, name), encoding="utf-8") as f:
        return f.read()


# ============================================================================
#  API
# ============================================================================
# Everything the GUI can do is a plain HTTP call, so the same rover is drivable
# from curl, a script, a gamepad bridge or a second machine.
#
#   GET   /api/state                 full snapshot (also pushed over /ws)
#   GET   /api/config                live configuration
#   PATCH /api/config                deep-merge a partial config tree
#   POST  /api/config/save           persist config.local.json
#   POST  /api/config/load           re-read config.local.json from disk
#   POST  /api/config/reset          back to built-in defaults (not saved)
#   POST  /api/config/push           re-send volatile driver params over CAN
#   POST  /api/can/up   /api/can/down
#   POST  /api/can/fix-queue         raise the tx queue live
#   POST  /api/can/one-shot          {"on": true} -- stop retrying dead nodes
#   POST  /api/can/recover           clear a jam / bus-off, rebuild the link
#   POST  /api/connect  /api/disconnect
#   POST  /api/enable                {"on": true}
#   POST  /api/estop    /api/estop/clear
#   POST  /api/faults/clear
#   POST  /api/faults/acknowledge     accept a wheel's zero after a homing fault, no re-home
#   POST  /api/home                  set-home; {"wheel": "FL"} for one module
#   POST  /api/home/go               steer back to stored home (driver-side)
#   POST  /api/recenter              rate-limited sweep of every module to 0
#   POST  /api/recover               disable -> set home -> connect -> enable
#   POST  /api/mode                  {"mode": "swerve|ackermann|crab|spin|
#                                              differential|manual|test"}
#   POST  /api/drive                 mode-specific command, feeds the watchdog
#   POST  /api/stop
#   POST  /api/steer/manual          {"wheel": "FL", "angle": -30}
#   POST  /api/test                  bench setpoints for one wheel
#   POST  /api/test/routine          {"kind": "steer_sweep", ...}
#   POST  /api/test/routine/stop
#   POST  /api/test/stop
#   POST  /api/motor                 {"group","wheel","action"} -- one motor
#   POST  /api/gains/read
#   POST  /api/gains/capture          adopt live Kp/Ki as the default for any gain never set
#   POST  /api/rc/reconnect          drop and re-open the MAVLink RC link
#                                    (RC is mapped server-side; while its link
#                                     is fresh /api/drive is ignored)
#   GET   /api/log


def create_app(ctl: Controller, auto_connect: bool = True,
               auto_home: bool = False) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        if auto_connect:
            ok, msg = await asyncio.to_thread(ctl.connect, auto_home)
            if not ok:
                ctl.emit("warn", f"auto-connect failed ({msg}); "
                                 "use Connect in the GUI once the bus is up")
        yield
        ctl.trigger_estop("server shutting down")
        await asyncio.to_thread(ctl.rc.stop)
        await asyncio.to_thread(ctl.disconnect)
        if ctl.cfg.autosave:
            try:
                await asyncio.to_thread(ctl.save_config_now)
            except Exception:  # noqa: BLE001 - shutdown must not raise
                pass

    app = FastAPI(title="Interplanetar Rover Control", version="2.0",
                  lifespan=lifespan)

    # ---------------------------------------------------------- state ------
    @app.get("/api/state")
    async def get_state():
        return ctl.snapshot()

    @app.post("/api/rc/reconnect")
    async def rc_reconnect(body: Optional[dict] = None):
        """Tear the RC link down and build it again.

        Config changes restart it on their own; this is for the case where
        nothing changed but the link is wedged -- the handset was off when the
        server started, or the USB cable was re-seated."""
        await asyncio.to_thread(ctl.rc.configure, ctl.cfg.rc, True)
        return {"ok": True, "rc": ctl.rc.snapshot()}

    @app.get("/api/log")
    async def get_log(limit: int = 100):
        return {"entries": list(ctl.log)[-limit:]}

    @app.get("/api/meta")
    async def get_meta():
        """Static vocabulary the GUI builds its forms from, so the action list
        lives in exactly one place."""
        return {
            "wheels": list(WHEELS),
            "modes": list(VALID_MODES),
            "cycle_modes": list(CYCLE_MODES),
            "hold_actions": list(HOLD_ACTIONS),
            "press_actions": list(PRESS_ACTIONS),
            "axis_actions": list(AXIS_ACTIONS),
            "rc_channels": RC_CHANNELS,
            "routines": ["steer_sweep", "steer_step", "drive_ramp", "drive_pulse"],
            "defaults": RoverConfig().to_dict(),
        }

    # ---------------------------------------------------------- bus --------
    @app.post("/api/connect")
    async def connect(body: Optional[dict] = None):
        home = bool((body or {}).get("auto_home", auto_home))
        ok, msg = await asyncio.to_thread(ctl.connect, home)
        if not ok:
            raise HTTPException(503, msg)
        return {"ok": True, "bus": msg}

    @app.post("/api/disconnect")
    async def disconnect(body: Optional[dict] = None):
        await asyncio.to_thread(ctl.disconnect)
        return {"ok": True}

    @app.post("/api/can/up")
    async def can_up(body: Optional[dict] = None):
        ok, msg = await asyncio.to_thread(ctl.bring_can_up)
        if not ok:
            raise HTTPException(503, msg)
        return {"ok": True, "msg": msg}

    @app.post("/api/can/down")
    async def can_down(body: Optional[dict] = None):
        ok, msg = await asyncio.to_thread(ctl.bring_can_down)
        if not ok:
            raise HTTPException(503, msg)
        return {"ok": True, "msg": msg}

    @app.post("/api/can/log/start")
    async def can_log_start(body: Optional[dict] = None):
        path = (body or {}).get("path") or None
        return await asyncio.to_thread(ctl.start_can_log, path)

    @app.post("/api/can/log/stop")
    async def can_log_stop(body: Optional[dict] = None):
        return await asyncio.to_thread(ctl.stop_can_log)

    @app.get("/api/can/log/download")
    async def can_log_download():
        """Hand back the current (or most recent) trace, so it can be pulled
        off the rover and opened with canplayer or anything else."""
        path = ctl._can_log.path
        if not path or not os.path.exists(path):
            raise HTTPException(404, "no CAN log has been written yet")
        return FileResponse(path, media_type="text/plain",
                            filename=os.path.basename(path))

    @app.post("/api/can/fix-queue")
    async def can_fix_queue(body: Optional[dict] = None):
        """Raise the interface's transmit queue right now: one `ip link set
        <channel> txqueuelen`, live, no down/up cycle, no reconnect needed.
        This is the direct fix for "No buffer space available" / ENOBUFS."""
        ok, msg = await asyncio.to_thread(ctl.fix_tx_queue)
        if not ok:
            raise HTTPException(503, msg)
        ctl.emit("info", msg)
        return {"ok": True, "msg": msg}

    @app.post("/api/can/one-shot")
    async def can_one_shot(body: dict):
        """Turn one-shot transmit on or off. Cycles the link, so the rover is
        E-STOPped first and comes back disabled."""
        ok, msg = await asyncio.to_thread(ctl.set_one_shot, bool(body.get("on")))
        if not ok:
            raise HTTPException(503, msg)
        return {"ok": True, "msg": msg, "one_shot": ctl.cfg.can.one_shot}

    @app.post("/api/can/recover")
    async def can_recover(body: Optional[dict] = None):
        """Clear a jam / bus-off / ENOBUFS storm: E-STOP, rebuild the link from
        the current config, re-open it. Comes back disabled."""
        ok, msg = await asyncio.to_thread(ctl.recover_bus)
        if not ok:
            raise HTTPException(503, msg)
        return {"ok": True, "msg": msg}

    # ---------------------------------------------------------- safety -----
    @app.post("/api/enable")
    async def enable(body: dict):
        ok = ctl.enable(bool(body.get("on", False)))
        return {"ok": ok, "enabled": ctl.enabled}

    @app.post("/api/estop")
    async def estop(body: Optional[dict] = None):
        ctl.trigger_estop(str((body or {}).get("reason", "")))
        return {"ok": True, "estop": True}

    @app.post("/api/estop/clear")
    async def estop_clear(body: Optional[dict] = None):
        ctl.clear_estop()
        return {"ok": True, "estop": False}

    @app.post("/api/faults/clear")
    async def faults_clear(body: Optional[dict] = None):
        await asyncio.to_thread(ctl.clear_faults)
        return {"ok": True}

    @app.post("/api/faults/acknowledge")
    async def faults_acknowledge(body: Optional[dict] = None):
        """Accept a wheel's current zero after a homing-affecting fault,
        without re-homing it. See Controller.acknowledge_drift."""
        wheel = str((body or {}).get("wheel", "")).upper()
        wheels = (wheel,) if wheel in WHEELS else None
        return await asyncio.to_thread(ctl.acknowledge_drift, wheels)

    # ---------------------------------------------------------- homing -----
    @app.post("/api/home")
    async def home(body: Optional[dict] = None):
        body = body or {}
        many = [str(w).upper() for w in body.get("wheels", [])
               if str(w).upper() in WHEELS]
        wheel = str(body.get("wheel", "")).upper()
        if many:
            wheels = tuple(many)
        elif wheel in WHEELS:
            wheels = (wheel,)
        else:
            wheels = None
        return await asyncio.to_thread(ctl.set_home, wheels)

    @app.post("/api/recover")
    async def recover(body: Optional[dict] = None):
        """The full sequence on demand: disable, set home, connect, enable."""
        return ctl.recover_now()

    @app.post("/api/recenter")
    async def recenter(body: Optional[dict] = None):
        ctl.recenter()
        return {"ok": True, "recentering": ctl.recentering}

    @app.post("/api/home/go")
    async def home_go(body: Optional[dict] = None):
        wheel = str((body or {}).get("wheel", "")).upper()
        wheels = (wheel,) if wheel in WHEELS else None
        await asyncio.to_thread(ctl.go_home, wheels)
        return {"ok": True}

    # ---------------------------------------------------------- motion -----
    @app.post("/api/mode")
    async def set_mode(body: dict):
        mode = str(body.get("mode", "")).lower()
        if mode == "spot":
            mode = "spin"
        if mode not in VALID_MODES:
            raise HTTPException(400, f"mode must be one of {VALID_MODES}")
        ctl.set_mode(mode)
        return {"ok": True, "mode": mode}

    @app.post("/api/drive")
    async def drive(body: dict):
        mode = body.get("mode")
        if mode is not None and str(mode).lower() not in VALID_MODES:
            raise HTTPException(400, f"mode must be one of {VALID_MODES}")
        ctl.set_command(body)
        return {"ok": True, "command": ctl.command.as_dict(),
                "steer_ready": ctl.steer_ready}

    @app.post("/api/scale")
    async def set_scale(body: dict):
        """The command scale every input shares. The GUI posts here instead of
        keeping its own copy, so the percentage on screen is the one driving."""
        return {"ok": True, "scale": ctl.set_scale(body.get("scale"))}

    @app.post("/api/stop")
    async def stop(body: Optional[dict] = None):
        ctl.set_command({"vx": 0, "vy": 0, "omega": 0, "speed": 0,
                         "boost": False})
        ctl.test_stop()
        return {"ok": True}

    @app.post("/api/steer/manual")
    async def steer_manual(body: dict):
        wheel = str(body.get("wheel", "")).upper()
        if wheel not in WHEELS:
            raise HTTPException(400, f"wheel must be one of {WHEELS}")
        ctl.set_manual_steer(wheel, body.get("angle", 0.0))
        return {"ok": True, "manual": ctl.manual_steer}

    # ------------------------------------------------------ test bench -----
    @app.post("/api/test")
    async def test_set(body: dict):
        return {"ok": True, "test": ctl.set_test(body or {})}

    @app.post("/api/test/routine")
    async def test_routine(body: dict):
        try:
            state = ctl.start_routine(str(body.get("kind", "")), body)
        except ValueError as e:
            raise HTTPException(400, str(e)) from e
        return {"ok": True, "test": state}

    @app.post("/api/test/routine/stop")
    async def test_routine_stop(body: Optional[dict] = None):
        ctl.stop_routine("stopped")
        return {"ok": True, "test": ctl.test.as_dict()}

    @app.post("/api/test/stop")
    async def test_stop(body: Optional[dict] = None):
        ctl.test_stop()
        return {"ok": True, "test": ctl.test.as_dict()}

    @app.post("/api/motor")
    async def motor(body: dict):
        try:
            res = await asyncio.to_thread(
                ctl.motor_action,
                str(body.get("group", "")).lower(),
                str(body.get("wheel", "")).upper(),
                str(body.get("action", "")).lower())
        except ValueError as e:
            raise HTTPException(400, str(e)) from e
        return {"ok": True, **res}

    # ---------------------------------------------------------- config -----
    @app.get("/api/config")
    async def get_config():
        return ctl.cfg.to_dict()

    @app.patch("/api/config")
    async def patch_config(body: dict):
        ctl.cfg.apply(body or {})
        info = ctl.on_config_changed(body or {})
        ctl.mark_config_dirty()
        return {"config": ctl.cfg.to_dict(), **info}

    @app.post("/api/config/save")
    async def save_config(body: Optional[dict] = None):
        path = await asyncio.to_thread(ctl.save_config_now)
        ctl.emit("info", f"config saved to {os.path.basename(path)}")
        return {"ok": True, "path": path}

    @app.post("/api/config/load")
    async def load_config(body: Optional[dict] = None):
        fresh = await asyncio.to_thread(RoverConfig.load, ctl.config_path)
        ctl.cfg.apply(fresh.to_dict())
        info = ctl.on_config_changed(fresh.to_dict())
        ctl.emit("info", "config reloaded from disk")
        return {"config": ctl.cfg.to_dict(), **info}

    @app.post("/api/config/reset")
    async def reset_config(body: Optional[dict] = None):
        section = (body or {}).get("section")
        defaults = RoverConfig().to_dict()
        patch = {section: defaults[section]} if section in defaults else defaults
        ctl.cfg.apply(patch)
        info = ctl.on_config_changed(patch)
        ctl.mark_config_dirty()
        ctl.emit("warn", f"config reset to defaults: {section or 'everything'}")
        return {"config": ctl.cfg.to_dict(), **info}

    @app.post("/api/config/push")
    async def push_config(body: Optional[dict] = None):
        group = (body or {}).get("group")
        if group in ("steer", "drive"):
            await asyncio.to_thread(ctl.push_group_params, group)
        else:
            await asyncio.to_thread(ctl.push_all_params)
        return {"ok": True}

    @app.post("/api/gains/read")
    async def gains_read(body: Optional[dict] = None):
        await asyncio.to_thread(ctl.read_gains)
        await asyncio.to_thread(ctl.read_motor_info)
        return {"ok": True}

    @app.post("/api/gains/capture")
    async def gains_capture(body: Optional[dict] = None):
        """Adopt the driver's current Kp/Ki as the config default for any gain
        never explicitly set -- see Controller.capture_gains. This is what
        makes a tuned feel survive a kill-switch power cycle."""
        group = (body or {}).get("group")
        group = group if group in ("steer", "drive") else None
        captured = await asyncio.to_thread(ctl.capture_gains, group)
        return {"ok": True, "captured": captured, "config": ctl.cfg.to_dict()}

    # ---------------------------------------------------------- ws ---------
    @app.websocket("/ws")
    async def ws(sock: WebSocket):
        await sock.accept()
        last_log = 0
        try:
            while True:
                snap = ctl.snapshot()
                entries = list(ctl.log)
                snap["log"] = entries[last_log:][-40:]
                last_log = len(entries)
                await sock.send_text(json.dumps(snap))
                # A message from the browser is a drive (or bench) command:
                # the low-latency path, and what feeds the watchdog.
                try:
                    msg = await asyncio.wait_for(sock.receive_text(), timeout=0.05)
                    body = json.loads(msg)
                    if body.get("_test"):
                        ctl.set_test(body)
                    else:
                        ctl.set_command(body)
                except asyncio.TimeoutError:
                    pass
                await asyncio.sleep(0.0)
        except (WebSocketDisconnect, RuntimeError, json.JSONDecodeError,
                ValueError):
            pass

    # ---------------------------------------------------------- static -----
    @app.middleware("http")
    async def no_cache(request, call_next):
        """The GUI is regenerated on every request from the constants at the
        bottom of this file, so never let a browser cache it."""
        response = await call_next(request)
        if not request.url.path.startswith("/api"):
            response.headers["Cache-Control"] = "no-store, must-revalidate"
        return response

    @app.get("/", response_class=HTMLResponse)
    async def index():
        return HTMLResponse(_web_asset("index.html"))

    @app.get("/static/style.css")
    async def style():
        return Response(_web_asset("style.css"), media_type="text/css")

    @app.get("/static/app.js")
    async def appjs():
        return Response(_web_asset("app.js"), media_type="application/javascript")

    @app.get("/static/ros.js")
    async def rosjs():
        return Response(_web_asset("ros.js"), media_type="application/javascript")

    # ---- ros2_control backend (rover/ros2_bridge.py) ----------------------
    def _ros():
        if ctl.ros is None:
            raise HTTPException(409, "not in ros2_control mode -- start with "
                                     "--backend ros2_control")
        return ctl.ros

    @app.get("/api/ros")
    async def ros_state():
        return _ros().snapshot()

    @app.get("/api/ros/log")
    async def ros_log(lines: int = 40):
        return {"path": _ros().proc_log, "lines": _ros().log_tail(lines)}

    @app.post("/api/ros/drivetrain")
    async def ros_drivetrain(body: dict):
        """{"action": "start"|"stop"|"restart", "mock": bool?}"""
        b = _ros()
        action = str(body.get("action", ""))
        mock = body.get("mock")
        if action in ("stop", "restart"):
            ctl.trigger_estop("drivetrain stopping")
            r = await asyncio.to_thread(b.stop_drivetrain)
            if action == "stop":
                return r
        if action in ("start", "restart"):
            r = await asyncio.to_thread(b.start_drivetrain,
                                        None if mock is None else bool(mock))
            if not r["ok"]:
                raise HTTPException(409, r["msg"])
            return r
        raise HTTPException(400, "action must be start, stop or restart")

    @app.post("/api/ros/controller")
    async def ros_controller(body: dict):
        """{"name": "<controller>", "activate": bool} -- a manual switch; the
        drive owner is pinned to match so the GUI does not switch it back."""
        b = _ros()
        name = str(body.get("name", ""))
        on = bool(body.get("activate"))
        from .ros2_bridge import DRIVE_CONTROLLER, STEER_CONTROLLER, WHEEL_CONTROLLER
        if name == DRIVE_CONTROLLER:
            b.set_owner("ros" if on else None)
        elif name in (STEER_CONTROLLER, WHEEL_CONTROLLER) and on:
            b.set_owner("gui")
        if not b.set_controller(name, on):
            raise HTTPException(503, "controller_manager not reachable")
        return {"ok": True}

    @app.post("/api/ros/explore")
    async def ros_explore(body: dict):
        """{"on": bool} -- start / stop frontier exploration (rover_exploration)."""
        b = _ros()
        if bool(body.get("on")):
            r = await asyncio.to_thread(b.start_exploration, ctl)
            if not r["ok"]:
                raise HTTPException(409, r["msg"])
            return r
        return await asyncio.to_thread(b.stop_exploration, "operator")

    @app.get("/api/ros/explore/log")
    async def ros_explore_log(lines: int = 30):
        b = _ros()
        try:
            with open(b.explore_log, encoding="utf-8", errors="replace") as f:
                tail = [l.rstrip() for l in f.readlines()[-lines:]]
        except OSError:
            tail = []
        return {"path": b.explore_log, "lines": tail}

    @app.post("/api/ros/owner")
    async def ros_owner(body: dict):
        """{"owner": "auto"|"ros"|"gui"}"""
        b = _ros()
        owner = str(body.get("owner", "auto"))
        b.set_owner(None if owner == "auto" else owner)
        return {"ok": True, "owner_override": b.owner_override}

    return app
