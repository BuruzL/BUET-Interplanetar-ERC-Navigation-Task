"""Privileged commands: getting sudo once, up front, and never blocking on it.

Why this exists
---------------
Every `ip link` change needs root. The old single-file server ran
`sudo ip link ...` from inside connect(), with a 5 s timeout. If sudo had no
cached password it printed a prompt in the middle of the start-up log, and if
nobody typed in time the command was killed and start-up carried on regardless
-- sometimes with the link already taken down by the first half of the
sequence.

The rule now:

  * The ONLY place a password is ever asked for is main.py's pre-flight, before
    anything else starts, with a clear message, no timeout, and Ctrl+C / Enter
    on an empty password meaning "skip it, carry on without link changes".
  * Everything after that runs `sudo -n` (non-interactive). With a cached
    password it just works; without one it fails in milliseconds with a message
    saying how to fix it. It can never sit waiting on a prompt.
  * While the server runs, a keep-alive refreshes the cached password so the
    GUI's CAN Up / CAN Down / one-shot / queue buttons keep working after the
    usual 15-minute sudo timeout.

To never be asked at all, give `ip` a passwordless sudo rule (see README.md).
"""
from __future__ import annotations

import subprocess
import sys
import threading
from typing import Optional

# Prefix for every privileged command after start-up: -n = never prompt.
SUDO = ("sudo", "-n")


def sudo_ready() -> bool:
    """True if sudo will run without asking (cached password, NOPASSWD rule,
    or already root)."""
    try:
        return subprocess.run([*SUDO, "true"], capture_output=True,
                              timeout=5).returncode == 0
    except Exception:  # noqa: BLE001 - no sudo binary, hung, anything
        return False


def sudo_hint(err: str) -> str:
    """Turn sudo's 'a password is required' into something actionable."""
    if "password is required" in (err or "").lower():
        return ("sudo needs a password and none is cached -- restart main.py "
                "from a terminal and enter it when asked, or add the "
                "passwordless `ip` rule from README.md")
    return err


def acquire_sudo(reason: str) -> bool:
    """Ask for the sudo password ONCE, interactively. Returns True if sudo is
    usable afterwards. Never raises, never times out on the user.

    Skipping (Ctrl+C, or three wrong passwords) is a normal answer, not an
    error: the caller carries on without making link changes.
    """
    if sudo_ready():
        return True
    if not sys.stdin.isatty():
        print(f"  !! {reason}, but there is no terminal to ask for the sudo "
              "password on -- skipping link changes.", flush=True)
        return False
    print("\n  " + reason + ".", flush=True)
    print("  Enter your sudo password to allow it, or press Ctrl+C to skip "
          "(the server still starts; link changes are just not made).\n",
          flush=True)
    try:
        ok = subprocess.run(["sudo", "-v"]).returncode == 0
    except KeyboardInterrupt:
        print("\n  -- skipped: no link changes will be made.\n", flush=True)
        return False
    except Exception as e:  # noqa: BLE001
        print(f"  !! could not run sudo: {e}", flush=True)
        return False
    if not ok:
        print("  -- sudo was not granted: no link changes will be made.\n",
              flush=True)
    return ok


class SudoKeepAlive:
    """Refresh the cached sudo password every minute while the server runs,
    so runtime `sudo -n` calls from the GUI buttons keep working."""

    def __init__(self, interval_s: float = 60.0):
        self.interval_s = interval_s
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="sudo-keepalive",
                                        daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(self.interval_s):
            try:
                subprocess.run([*SUDO, "-v"], capture_output=True, timeout=5)
            except Exception:  # noqa: BLE001 - best effort only
                pass

    def stop(self) -> None:
        self._stop.set()
