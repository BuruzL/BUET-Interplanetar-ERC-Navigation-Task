#!/usr/bin/env python3
"""rover_start -- check what is connected, pick the navigation mode, launch.

    ros2 run rover_bringup rover_start                 # interactive
    ros2 run rover_bringup rover_start ekf:=false      # extra args go to real_bringup

  Livox Mid-360 present  -> nav:=gseg|fdem  (FAST-LIO + SC-PGO + FastDEM + Nav2;
                            ZED 2i, if plugged in, as camera / depth only, tracking OFF)
  Livox missing          -> waits, re-checking every few seconds, and starts the lidar
                            stack by itself the moment the lidar answers. Meanwhile:
                              [z] ZED 2i navigation (nav:=zed, ZED tracking +
                                  TF map -> odom -> base_footprint, nav2_params_zed.yaml)
                              [l] start the lidar stack anyway (it waits at its gate)
                              [q] quit
Also warns (and offers to stop) wheel-control.service, which would own can0.
"""
import json
import os
import select
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory

R, G, Y, C, B, D, X = "\033[31m", "\033[32m", "\033[33m", "\033[36m", "\033[1m", "\033[2m", "\033[0m"


def livox_net():
    try:
        cfg = os.path.join(get_package_share_directory("livox_ros_driver2"), "config", "MID360_config.json")
        d = json.load(open(cfg))
        return d["lidar_configs"][0]["ip"], d["MID360"]["host_net_info"]["point_data_ip"]
    except Exception:  # noqa: BLE001
        return "192.168.1.117", "192.168.1.2"


def lidar_status(lidar_ip, host_ip):
    """(present, text)"""
    iface = None
    try:
        for line in subprocess.run(["ip", "-o", "-4", "addr"], capture_output=True, text=True,
                                   timeout=2).stdout.splitlines():
            p = line.split()
            if len(p) > 3 and p[3].split("/")[0] == host_ip:
                iface = p[1]
    except Exception:  # noqa: BLE001
        pass
    if iface is None:
        return False, f"host IP {host_ip} not on any interface → Ethernet cable unplugged / lidar unpowered"
    try:
        carrier = open(f"/sys/class/net/{iface}/carrier").read().strip() == "1"
    except OSError:
        carrier = False
    if not carrier:
        return False, f"{iface}: NO CARRIER → Ethernet cable / lidar power"
    ping = subprocess.run(["ping", "-c", "1", "-W", "1", "-I", iface, lidar_ip],
                          capture_output=True).returncode == 0
    if not ping:
        return False, f"{iface} link up but {lidar_ip} does not answer ping → lidar booting? wrong IP?"
    return True, f"{lidar_ip} answers on {iface}"


def zed_present():
    try:
        return "2b03" in subprocess.run(["lsusb"], capture_output=True, text=True, timeout=2).stdout.lower()
    except Exception:  # noqa: BLE001
        return False


def service_active(name="wheel-control.service"):
    return subprocess.run(["systemctl", "is-active", "--quiet", name]).returncode == 0


def ask(prompt, timeout):
    """Non-blocking single-line read: returns the stripped line or None."""
    print(prompt, end="", flush=True)
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    if r:
        return sys.stdin.readline().strip().lower()
    print("\r\033[K", end="", flush=True)
    return None


def launch(mode, zed, extra):
    args = ["ros2", "launch", "rover_bringup", "real_bringup.launch.py",
            f"nav:={'zed' if mode == 'zed' else 'gseg'}", f"zed:={'true' if zed else 'false'}", *extra]
    print(f"\n{G}{B}▶ {' '.join(args)}{X}\n", flush=True)
    os.execvp(args[0], args)          # the launch owns the terminal (Ctrl+C stops it)


def main():
    extra = [a for a in sys.argv[1:] if ":=" in a]
    lidar_ip, host_ip = livox_net()
    print(f"{C}{B}══════════ ARCh ROVER · start ══════════{X}")

    if service_active():
        print(f"{Y}⚠ wheel-control.service (standalone GUI) owns can0 — real_bringup stops it "
              f"automatically and runs the ROS web GUI on :8080 instead{X}")

    zed = zed_present()
    ok, text = lidar_status(lidar_ip, host_ip)
    print(f" {'✔' if ok else '✘'} LIDAR  Livox Mid-360: {(G if ok else R) + text + X}")
    print(f" {'✔' if zed else '✘'} ZED    ZED 2i: {(G + 'on USB' if zed else R + 'not on USB (lsusb | grep 2b03)') + X}")

    if ok:
        print(f"{G}→ lidar found: lidar navigation{X}"
              + (f"{G}, ZED 2i as camera / depth only (tracking OFF){X}" if zed else ""))
        launch("lidar", zed, extra)

    # lidar missing: wait, offer the ZED
    print(f"\n{Y}{B}⏳ LIDAR NOT CONNECTED — waiting for it{X}{Y} (the lidar stack starts by itself "
          f"when it answers){X}")
    t0 = time.monotonic()
    while True:
        zed = zed_present()
        menu = (f"  {D}[{int(time.monotonic() - t0):>3d} s]{X} "
                f"{B}[z]{X} ZED 2i navigation {'(' + G + 'ZED ✔' + X + ')' if zed else '(' + R + 'ZED ✘' + X + ')'}  "
                f"{B}[l]{X} lidar stack anyway (waits)  {B}[q]{X} quit  "
                f"{D}— or just wait{X}  > ")
        a = ask(menu, 4.0)
        if a == "q":
            print("bye")
            return
        if a == "z":
            if not zed:
                print(f"  {R}✘ no ZED 2i on USB — plug it into a USB3 port first{X}")
                continue
            print(f"{C}→ ZED 2i navigation: ZED tracking publishes map → odom → base_footprint, "
                  f"Nav2 on nav2_params_zed.yaml, no lidar stack{X}")
            launch("zed", True, extra)
        if a == "l":
            launch("lidar", zed, extra)
        ok, text = lidar_status(lidar_ip, host_ip)
        if ok:
            print(f"\n{G}{B}✔ LIDAR CONNECTED{X}{G} — {text} → lidar navigation{X}")
            launch("lidar", zed_present(), extra)
        if a is not None:
            print(f"  {D}lidar: {text}{X}")


if __name__ == "__main__":
    main()
