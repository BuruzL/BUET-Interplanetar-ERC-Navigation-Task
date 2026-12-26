#!/usr/bin/env python3
"""
INTERPLANETAR -- rover swerve control server + GUI.

A 4-module independent-steering (swerve) rover: four steering actuators and
four drive actuators on one CAN bus, driven from the browser GUI, a keyboard,
a gamepad, or a SIYI UniRC 7 Pro handset through the Pixhawk.

    python3 main.py                      # real rover on can0, RC on
    python3 main.py --sim                # no hardware
    python3 main.py --backend ros2_control            # drive + inspect ros2_control
    python3 main.py --backend ros2_control --attach   # drivetrain already running
    python3 main.py --backend ros2_control --mock-hardware   # ros2_control, no motors
    python3 main.py --self-test          # run the checks
    python3 main.py --no-rc              # without the MAVLink RC link
    python3 main.py --rc-port /dev/serial/by-id/<pixhawk>

Then open http://<jetson-ip>:8080. (Started through ROS -- `ros2 run
wheel_control_gui wheel_control_gui` or real_bringup -- it listens on 8081.)

--backend ros2_control: this process does NOT open can0. It starts (or with
--attach, joins) rover_bringup/drivetrain.launch.py -- controller_manager +
steadywin_hardware -- and the same GUI drives it through ros2_control: modes
swerve/ackermann/crab/spin as cmd_vel via twist_mux (the path Nav2 and
/cmd_vel use), diff/manual/test bench as joint commands, homing / faults /
params / E-STOP through the hardware's services. See rover/ros2_bridge.py.

Start-up pipeline (each step in its own module, see README.md):

    1. load config.local.json                      rover/config.py
    2. pre-flight, while the terminal is quiet     rover/preflight.py
         CAN link: check it, and ONLY if it needs changing ask for sudo once
         (no timeout; Ctrl+C skips and nothing is touched)
         RC port:  say whether the Pixhawk is there and openable
    3. controller: bus, control loop, safety,      rover/controller.py
       RC reader thread (always on)                rover/rc.py
    4. HTTP/WebSocket API + GUI                    rover/api.py, rover/web/
    5. auto-connect, then serve until Ctrl+C

RC is always read. Whether the handset or the GUI drives is yours to choose
while it runs: switch the handset off, or untick "RC input enabled" in
Setup -> Controls, and the GUI drives. Enable and E-STOP stay on the GUI.

Homing is deliberate, never automatic. Align the wheels, then press Set Home
once. Pass --auto-home only if you really want the old behaviour.
"""
from __future__ import annotations

import argparse
import sys

from rover.config import CONFIG_PATH, RoverConfig


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Interplanetar rover swerve control server",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="examples:\n"
               "  python3 main.py\n"
               "  python3 main.py --channel can0 --bring-up-can\n"
               "  python3 main.py --sim\n"
               "  python3 main.py --self-test\n")
    p.add_argument("--channel", default=None,
                   help="SocketCAN interface name (overrides the saved config)")
    p.add_argument("--bitrate", type=int, default=None,
                   help="CAN bitrate (overrides the saved config)")
    p.add_argument("--sim", action="store_true",
                   help="simulated rover -- exercise the GUI, the kinematics "
                        "and the bindings with no hardware attached")
    p.add_argument("--bring-up-can", action="store_true",
                   help="(re)configure and bring the CAN link up before "
                        "connecting, even if it already looks right")
    p.add_argument("--config", default=CONFIG_PATH,
                   help="path to the persisted config (default: "
                        "config.local.json next to main.py)")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--backend", choices=("can", "sim", "ros2_control"), default="can",
                   help="can: own can0 (the standalone behaviour). sim: same as "
                        "--sim. ros2_control: drive through controller_manager / "
                        "steadywin_hardware, which owns can0")
    p.add_argument("--attach", action="store_true",
                   help="ros2_control: the drivetrain is already running (e.g. "
                        "real_bringup); do not start or stop it")
    p.add_argument("--mock-hardware", action="store_true",
                   help="ros2_control: start the drivetrain on mock_components "
                        "(no motors, no CAN)")
    p.add_argument("--no-connect", action="store_true",
                   help="start the server without opening the bus")
    p.add_argument("--auto-home", action="store_true",
                   help="run set-home on connect, making wherever the wheels "
                        "are sitting the new zero. OFF by default: it rewrites "
                        "the stored zero every time the bus is re-opened, so a "
                        "reconnect after the wheels have been nudged silently "
                        "moves the rover's idea of straight ahead. Align the "
                        "wheels and press Set Home in the GUI instead")
    p.add_argument("--no-auto-home", action="store_true",
                   help=argparse.SUPPRESS)   # accepted for compatibility
    p.add_argument("--rc", action="store_true",
                   help=argparse.SUPPRESS)   # RC is always on now; kept so old
                                             # command lines still work
    p.add_argument("--no-rc", action="store_true",
                   help="start without the MAVLink RC link (it is on by "
                        "default)")
    p.add_argument("--rc-port", default=None,
                   help="MAVLink source the RC channels are read from -- a "
                        "serial port, or udp:host:port (overrides the config)")
    p.add_argument("--ask-sudo", action="store_true",
                   help="ask for the sudo password at start-up even if the "
                        "CAN link needs no changes, so the GUI's CAN Up/Down "
                        "and one-shot buttons work later")
    p.add_argument("--no-sudo", action="store_true",
                   help="never ask for sudo; report link problems and the "
                        "commands to fix them instead")
    p.add_argument("--self-test", action="store_true",
                   help="run the kinematics, control-law and simulator checks")
    return p


def main() -> None:
    args = build_parser().parse_args()
    if args.self_test:
        from rover.selftest import self_test
        sys.exit(self_test())

    try:
        import uvicorn
        from rover.api import create_app
        from rover.controller import Controller
    except ImportError as e:
        sys.exit(f"missing dependency: {e.name} -- "
                 'pip install fastapi "uvicorn[standard]" python-can pymavlink')
    from rover.preflight import preflight_can, preflight_rc

    # 1. configuration -----------------------------------------------------
    cfg = RoverConfig.load(args.config)
    # Command-line bus settings win over the saved config, so a one-off
    # `--channel can1` does not have to be undone in the file afterwards.
    if args.channel:
        cfg.can.channel = args.channel
    if args.bitrate:
        cfg.can.bitrate = args.bitrate
    if args.rc_port:
        if args.rc_port.startswith(("udp:", "udpin:", "udpout:", "tcp:")):
            cfg.rc.udp = args.rc_port
        else:
            cfg.rc.port, cfg.rc.udp = args.rc_port, ""
    # RC is always read unless explicitly turned off for this run. Who drives
    # (handset or GUI) is decided live, not here.
    cfg.rc.enabled = not args.no_rc
    if args.backend == "sim":
        args.sim = True
    ros2 = args.backend == "ros2_control" and not args.sim

    print("\n  Interplanetar rover -- pre-flight\n", flush=True)

    # 2. pre-flight: the only place anything may ask the operator ----------
    keepalive = None
    if ros2:
        print("  pre-flight: ros2_control backend -- steadywin_hardware owns the "
              "CAN link, no link checks here", flush=True)
    elif not args.sim:
        link_ok, keepalive = preflight_can(cfg, bring_up=args.bring_up_can,
                                           ask_sudo=args.ask_sudo,
                                           allow_sudo=not args.no_sudo)
        if args.bring_up_can and not link_ok:
            print("\n  !! --bring-up-can was given but the link is not up -- "
                  "stopping here.\n", flush=True)
            sys.exit(1)
    else:
        print("  pre-flight: simulated bus (--sim), no CAN link checks",
              flush=True)
    preflight_rc(cfg)

    # 3-5. controller, API, serve --------------------------------------------
    ctl = Controller(cfg, sim=args.sim, config_path=args.config,
                     backend="ros2_control" if ros2 else "can")
    bridge = None
    if ros2:
        from rover.ros2_bridge import get_bridge
        bridge = get_bridge(ctl.emit, attach=args.attach, mock=args.mock_hardware,
                            can_interface=cfg.can.channel)
        ctl.ros = bridge
        if not args.attach:
            r = bridge.start_drivetrain()
            if not r["ok"]:
                print(f"\n  !! {r['msg']}\n", flush=True)
    app = create_app(ctl, auto_connect=not args.no_connect,
                     auto_home=args.auto_home and not args.no_auto_home)
    print(f"\n  Interplanetar rover GUI  ->  http://{args.host}:{args.port}\n",
          flush=True)
    try:
        uvicorn.run(app, host=args.host, port=args.port, log_level="warning")
    finally:
        if bridge is not None:
            bridge.shutdown()
        if keepalive is not None:
            keepalive.stop()


if __name__ == "__main__":
    main()
