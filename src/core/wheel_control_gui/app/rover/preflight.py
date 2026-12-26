"""Start-up pre-flight: everything that might need the operator, done first.

main.py runs this BEFORE the controller, the RC thread or the web server
exist, so the terminal is quiet and any question is asked once, clearly, with
no timeout:

  1. CAN link   -- read `ip -details link show <channel>` (no sudo needed to
                   read). Only if something actually has to change (link down,
                   wrong bitrate, one-shot missing, --bring-up-can, tiny tx
                   queue) is sudo asked for, and the link is fixed right here.
                   A correctly configured link means no password prompt at all.
  2. RC port    -- say plainly whether the Pixhawk port exists and whether this
                   user may open it, instead of the RC pill just turning red.

Declining sudo is fine: the server still starts, nothing is half-changed, and
the exact commands to run by hand are printed.
"""
from __future__ import annotations

import importlib.util
import os
import re
import subprocess
from dataclasses import dataclass
from typing import Optional, Tuple

from .canlink import set_can_queue_len, setup_can_interface
from .config import RoverConfig
from .system import SudoKeepAlive, acquire_sudo, sudo_ready


@dataclass
class LinkInfo:
    up: bool
    one_shot: bool
    bitrate: Optional[int]
    qlen: Optional[int]


def read_link(channel: str) -> Optional[LinkInfo]:
    """The interface as the kernel sees it right now, or None if it does not
    exist (driver not loaded, wrong name)."""
    try:
        out = subprocess.run(["ip", "-details", "link", "show", channel],
                             capture_output=True, timeout=3)
    except Exception:  # noqa: BLE001
        return None
    if out.returncode != 0:
        return None
    text = out.stdout.decode(errors="replace")
    first = text.splitlines()[0] if text else ""
    m = re.search(r"<([^>]*)>", first)
    flags = m.group(1).split(",") if m else []
    br = re.search(r"\bbitrate (\d+)", text)
    ql = re.search(r"\bqlen (\d+)", first)
    return LinkInfo(up="UP" in flags,
                    one_shot="ONE-SHOT" in text.upper(),
                    bitrate=int(br.group(1)) if br else None,
                    qlen=int(ql.group(1)) if ql else None)


def _manual_commands(cfg: RoverConfig) -> str:
    c = cfg.can
    return (f"      sudo ip link set {c.channel} down\n"
            f"      sudo ip link set {c.channel} type can bitrate {c.bitrate} "
            f"restart-ms 100 one-shot {'on' if c.one_shot else 'off'}\n"
            f"      sudo ip link set {c.channel} txqueuelen {c.tx_queue_target}\n"
            f"      sudo ip link set {c.channel} up")


def preflight_can(cfg: RoverConfig, bring_up: bool = False,
                  ask_sudo: bool = False, allow_sudo: bool = True
                  ) -> Tuple[bool, Optional[SudoKeepAlive]]:
    """Check (and if needed, fix) the CAN link. Returns (link_ok, keepalive).

    link_ok is False only when the link is known to be unusable -- missing,
    or down and not brought up. A link that is up but not quite configured
    as the config asks is still usable, so it is reported, not fatal.
    """
    c = cfg.can
    print(f"  pre-flight: CAN link {c.channel}", flush=True)
    info = read_link(c.channel)
    if info is None:
        print(f"  !! {c.channel} does not exist -- CAN driver not loaded, or "
              "the wrong --channel. The server still starts; press Connect "
              "once the interface is there.", flush=True)
        return False, None

    wrong = []
    if bring_up:
        wrong.append("--bring-up-can was given")
    if not info.up:
        wrong.append("the link is down")
    if info.bitrate is not None and info.bitrate != int(c.bitrate):
        wrong.append(f"bitrate is {info.bitrate}, config says {c.bitrate}")
    # Both directions. This used to read `if c.one_shot and not info.one_shot`,
    # which meant the setting was only ever honoured on the way ON: turning
    # one-shot off in the config left a link that already had it in one-shot
    # for ever, and the pre-flight printed "ok" about the very mode it had
    # been asked to leave.
    if bool(c.one_shot) != bool(info.one_shot):
        wrong.append(f"one-shot mode is {'on' if info.one_shot else 'off'}, "
                     f"config asks for {'on' if c.one_shot else 'off'}")
    queue_low = info.qlen is not None and info.qlen < c.tx_queue_warn_below
    if queue_low and not wrong:
        wrong_q = f"tx queue is only {info.qlen} frames"
    else:
        wrong_q = ""

    if not wrong and not wrong_q:
        print(f"     ok -- up @ {info.bitrate or c.bitrate} bps"
              f"{', one-shot' if info.one_shot else ''}"
              f"{f', txqueuelen {info.qlen}' if info.qlen else ''}", flush=True)
        if ask_sudo and allow_sudo:
            granted = acquire_sudo("You asked for sudo up front (--ask-sudo), "
                                   "so the GUI's CAN buttons will work")
        else:
            granted = sudo_ready()      # NOPASSWD rule or a cached password
        return True, _keepalive(granted)

    reason = f"{c.channel} needs changing: " + "; ".join(wrong or [wrong_q])
    if not allow_sudo:
        print(f"  !! {reason}. --no-sudo given, so not touching it. "
              "To fix it by hand:\n" + _manual_commands(cfg), flush=True)
        return info.up, None

    if not acquire_sudo(reason):
        print("  !! Leaving the link exactly as it is. To fix it by hand:\n"
              + _manual_commands(cfg), flush=True)
        return info.up, None

    if wrong:
        ok, msg = setup_can_interface(c.channel, c.bitrate,
                                      c.tx_queue_target, bool(c.one_shot))
    else:
        ok, msg = set_can_queue_len(c.channel, c.tx_queue_target)
    print(("     ok -- " if ok else "  !! ") + msg, flush=True)
    after = read_link(c.channel)
    return bool(after and after.up), _keepalive(True)


def _keepalive(granted: bool) -> Optional[SudoKeepAlive]:
    if not granted:
        return None
    ka = SudoKeepAlive()
    ka.start()
    return ka


def preflight_rc(cfg: RoverConfig) -> None:
    """Report, don't block: the RC link retries on its own, and the rover
    drives from the GUI whether or not the handset is there."""
    rc = cfg.rc
    if not rc.enabled:
        print("  pre-flight: RC input off (--no-rc)", flush=True)
        return
    if importlib.util.find_spec("pymavlink") is None:
        print("  !! RC: pymavlink is not installed -- pip install pymavlink "
              "(the rover still runs from the GUI)", flush=True)
        return
    src = (rc.udp or "").strip()
    if not src and importlib.util.find_spec("serial") is None:
        print("  !! RC: pyserial is not installed -- pip install pyserial "
              "(the rover still runs from the GUI)", flush=True)
        return
    if src:
        print(f"  pre-flight: RC over {src}", flush=True)
        return
    port = rc.port
    print(f"  pre-flight: RC on {port}", flush=True)
    if not os.path.exists(port):
        print("     Pixhawk not found -- RC will connect by itself as soon as "
              "it is plugged in", flush=True)
    elif not os.access(port, os.R_OK | os.W_OK):
        print("  !! no permission to open it -- run: sudo usermod -aG dialout "
              "$USER, then log out and back in. The rover still runs from "
              "the GUI.", flush=True)
    else:
        print("     ok -- port present and readable", flush=True)
