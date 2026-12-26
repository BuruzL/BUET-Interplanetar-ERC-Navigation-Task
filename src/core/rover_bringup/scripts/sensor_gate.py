#!/usr/bin/env python3
"""sensor_gate -- hold the rest of the stack back until a sensor is really there.

real_bringup starts the localisation / mapping / navigation stages only when
this node exits, and it exits (code 0) the moment the watched topic delivers
data. Until then it never crashes the launch: every `period` seconds it prints
that it is waiting, what it has checked (e.g. whether the lidar's Ethernet
link has carrier) and what to do - including how to use the other sensor.

    ros2 run rover_bringup sensor_gate.py --ros-args \
        -p topic:=/livox/lidar -p type:=livox_ros_driver2/msg/CustomMsg -p label:="Livox Mid-360"
"""
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

R, G, Y, C, B, X = "\033[31m", "\033[32m", "\033[33m", "\033[36m", "\033[1m", "\033[0m"


def _msg_type(name):
    pkg, _, typ = name.split("/")
    return getattr(__import__(f"{pkg}.msg", fromlist=[typ]), typ)


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def link_state(host_ip):
    """(ok, text) for the interface that should carry host_ip."""
    if not host_ip:
        return None, ""
    try:
        out = subprocess.run(["ip", "-o", "-4", "addr"], capture_output=True, text=True, timeout=2).stdout
    except Exception:  # noqa: BLE001
        return None, ""
    for line in out.splitlines():
        p = line.split()
        if len(p) > 3 and p[3].split("/")[0] == host_ip:
            carrier = _read(f"/sys/class/net/{p[1]}/carrier") == "1"
            return carrier, (f"{host_ip} on {p[1]}: link {'UP' if carrier else 'NO CARRIER'}")
    return False, f"host IP {host_ip} is not on any interface (cable unplugged / lidar off)"


def usb_present(vendor):
    if not vendor:
        return None
    try:
        return vendor in subprocess.run(["lsusb"], capture_output=True, text=True, timeout=2).stdout.lower()
    except Exception:  # noqa: BLE001
        return None


class SensorGate(Node):
    def __init__(self):
        super().__init__("sensor_gate")
        p = self.declare_parameter
        self.topic = p("topic", "/livox/lidar").value
        self.type = p("type", "livox_ros_driver2/msg/CustomMsg").value
        self.label = p("label", "Livox Mid-360").value
        self.host_ip = p("host_ip", "").value            # lidar: link check
        self.usb_vendor = p("usb_vendor", "").value.lower()   # camera: lsusb check
        self.todo = p("todo", "").value
        self.alternative = p("alternative", "").value
        self.releases = p("releases", "the rest of the stack").value
        self.period = float(p("period", 5.0).value)
        self.min_msgs = int(p("min_msgs", 3).value)
        self.count = 0
        self.t0 = time.monotonic()
        self.done = False
        self.create_subscription(_msg_type(self.type), self.topic, self._on_msg,
                                 qos_profile_sensor_data, raw=True)
        self.create_timer(self.period, self._status)
        print(f"{C}  ⏳ waiting for {B}{self.label}{X}{C} ({self.topic}) before starting "
              f"{self.releases}{X}", flush=True)

    def _on_msg(self, _):
        self.count += 1
        if self.count >= self.min_msgs and not self.done:
            self.done = True
            print(f"{G}{B}  ✔ {self.label.upper()} CONNECTED{X}{G} — {self.topic} is publishing after "
                  f"{time.monotonic() - self.t0:.0f} s → starting {self.releases}{X}", flush=True)

    def _status(self):
        if self.done:
            return
        waited = time.monotonic() - self.t0
        lines = [f"{R}{B}  ✘ {self.label.upper()} DISCONNECTED{X}{R} — no data on {self.topic} "
                 f"for {waited:.0f} s; {self.releases} is on hold (nothing crashed){X}"]
        ok, text = link_state(self.host_ip)
        if text:
            lines.append(f"      {(G + '✔ ') if ok else (R + '✘ ')}{text}{X}")
        usb = usb_present(self.usb_vendor)
        if usb is not None:
            lines.append(f"      {(G + '✔ USB device found') if usb else (R + '✘ not on USB (lsusb)')}{X}")
        if self.todo:
            lines.append(f"      {Y}→ {self.todo}{X}")
        if self.alternative:
            lines.append(f"      {C}→ {self.alternative}{X}")
        print("\n".join(lines), flush=True)


def main():
    rclpy.init()
    node = SensorGate()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    ok = node.done
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
