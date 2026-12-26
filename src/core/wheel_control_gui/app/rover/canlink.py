"""SocketCAN link management through `ip link`.

Every privileged call goes through `sudo -n`, so nothing here can ever stop
and wait for a password. The password, if one is needed, is asked for once by
main.py's pre-flight -- see rover/system.py."""
from __future__ import annotations

import subprocess
import time
from typing import Optional, Tuple

from .system import SUDO, sudo_hint


# --- link management (ip link) ----------------------------------------------
# This server never guesses at a serial port or adapter type; it brings the
# kernel SocketCAN interface up or down with `ip link`. Needs sudo for
# `ip link`, non-interactively (cached by the pre-flight, or a NOPASSWD rule).
def setup_can_interface(channel: str, bitrate: int, queue_len: int = 1000,
                        one_shot: bool = False) -> Tuple[bool, str]:
    # The link is taken down first (bitrate and ctrlmode can only change while
    # it is down). If anything after that fails, it is brought straight back
    # up with whatever settings it had, so a failed reconfigure can never
    # leave the rover with no bus at all -- which is what used to happen when
    # sudo timed out half way through this sequence.
    went_down = False
    try:
        subprocess.run([*SUDO, "ip", "link", "set", channel, "down"],
                       check=True, capture_output=True, timeout=5)
        went_down = True
        time.sleep(0.2)
        subprocess.run([*SUDO, "ip", "link", "set", channel, "type", "can",
                        "bitrate", str(int(bitrate)), "restart-ms", "100",
                        "one-shot", "on" if one_shot else "off"],
                       check=True, capture_output=True, timeout=5)
        subprocess.run([*SUDO, "ip", "link", "set", channel, "txqueuelen",
                        str(int(queue_len))],
                       check=True, capture_output=True, timeout=5)
        subprocess.run([*SUDO, "ip", "link", "set", channel, "up"],
                       check=True, capture_output=True, timeout=5)
        return True, (f"{channel} up @ {bitrate} bps"
                      + (", one-shot" if one_shot else ""))
    except subprocess.CalledProcessError as e:
        err = e.stderr.decode(errors="replace").strip() if e.stderr else str(e)
        err = sudo_hint(err)
        return False, f"ip link setup failed: {err}{_restore_up(channel, went_down)}"
    except subprocess.TimeoutExpired:
        return False, ("ip link setup timed out"
                       + _restore_up(channel, went_down))
    except Exception as e:  # noqa: BLE001
        return False, f"ip link setup error: {e}{_restore_up(channel, went_down)}"


def _restore_up(channel: str, went_down: bool) -> str:
    """Best-effort: bring a link we took down back up, unchanged."""
    if not went_down:
        return " (link left as it was)"
    try:
        subprocess.run([*SUDO, "ip", "link", "set", channel, "up"],
                       check=True, capture_output=True, timeout=5)
        return " (link brought back up with its previous settings)"
    except Exception:  # noqa: BLE001
        return f" -- and {channel} could not be brought back up: run `sudo ip link set {channel} up`"


def bring_down_can(channel: str) -> Tuple[bool, str]:
    """Kill the SocketCAN link at the OS level. The caller must disable every
    motor first -- a hard link-down gives them no chance to hear a disable."""
    try:
        subprocess.run([*SUDO, "ip", "link", "set", channel, "down"],
                       check=True, capture_output=True, timeout=5)
        return True, f"{channel} down"
    except subprocess.CalledProcessError as e:
        err = e.stderr.decode(errors="replace").strip() if e.stderr else str(e)
        err = sudo_hint(err)
        return False, f"ip link down failed: {err}"
    except subprocess.TimeoutExpired:
        return False, "ip link down timed out (is sudo asking for a password?)"
    except Exception as e:  # noqa: BLE001
        return False, f"ip link down error: {e}"


def set_can_queue_len(channel: str, length: int) -> Tuple[bool, str]:
    """Raise the interface's transmit queue depth without touching anything
    else -- no down/up cycle, no dropped link, nothing to reconnect.

    This is the one-line reason ENOBUFS ("No buffer space available") happens
    at all: SocketCAN's default queue is 10 frames, and a node that has gone
    quiet (kill switch, unplugged, still booting) gets every frame it should
    have ACKed retransmitted forever, which fills a 10-deep queue in well
    under a second. `setup_can_interface` already sets this to 1000 as part of
    bringing the link up, but that only runs through "CAN Up" or --bring-up-can
    -- an interface already up before this server ever touched it (systemd,
    udev, another script) keeps whatever queue length it was given. This is
    the fix for exactly that case: no full re-configure needed.
    """
    try:
        subprocess.run([*SUDO, "ip", "link", "set", channel, "txqueuelen",
                        str(int(length))],
                       check=True, capture_output=True, timeout=5)
        return True, f"{channel} txqueuelen -> {length}"
    except subprocess.CalledProcessError as e:
        err = e.stderr.decode(errors="replace").strip() if e.stderr else str(e)
        err = sudo_hint(err)
        return False, (f"txqueuelen change failed: {err} -- run this yourself: "
                       f"sudo ip link set {channel} txqueuelen {length}")
    except subprocess.TimeoutExpired:
        return False, ("txqueuelen change timed out (is sudo asking for a "
                       f"password?) -- run: sudo ip link set {channel} "
                       f"txqueuelen {length}")
    except Exception as e:  # noqa: BLE001
        return False, f"txqueuelen change error: {e}"


def get_can_one_shot(channel: str) -> Optional[bool]:
    """Whether the controller is in one-shot mode. None if it cannot be read."""
    try:
        out = subprocess.check_output(["ip", "-details", "link", "show", channel],
                                      stderr=subprocess.DEVNULL, timeout=3).decode()
    except Exception:  # noqa: BLE001
        return None
    return "ONE-SHOT" in out.upper()


def restart_can(channel: str) -> Tuple[bool, str]:
    """Ask the controller to recover from bus-off without a full down/up.

    Only legal while the interface is actually bus-off; on a healthy link the
    kernel answers EINVAL, which is not worth surfacing as a failure.
    """
    try:
        subprocess.run([*SUDO, "ip", "link", "set", channel, "type", "can",
                        "restart"], check=True, capture_output=True, timeout=5)
        return True, f"{channel} controller restarted"
    except subprocess.CalledProcessError as e:
        err = e.stderr.decode(errors="replace").strip() if e.stderr else str(e)
        err = sudo_hint(err)
        if "invalid argument" in err.lower():
            return True, f"{channel} was not bus-off, nothing to restart"
        return False, f"restart failed: {err}"
    except subprocess.TimeoutExpired:
        return False, "restart timed out (is sudo asking for a password?)"
    except Exception as e:  # noqa: BLE001
        return False, f"restart error: {e}"


def get_can_state(channel: str) -> str:
    try:
        out = subprocess.check_output(["ip", "-details", "link", "show", channel],
                                      stderr=subprocess.DEVNULL, timeout=3).decode()
        for line in out.splitlines():
            if "state" in line and "berr-counter" in line:
                parts = line.strip().split()
                return parts[2] if len(parts) > 2 else "UNKNOWN"
    except Exception:
        pass
    return "UNKNOWN"
