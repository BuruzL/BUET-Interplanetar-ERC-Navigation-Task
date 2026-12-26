"""CAN transport: SocketCAN bus, candump logger, backend selection."""
from __future__ import annotations

import errno
import os
import queue
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

from .protocol import (
    Protocol,
)

# ============================================================================
#  TRANSPORT
# ============================================================================
# Three backends behind the same three methods (send / recv / shutdown):
#
#   RealBus -- python-can's socketcan backend. There is no port or adapter type
#              to choose, just the interface name. Bring the link up first with
#              `ip link`, with --bring-up-can, or with the GUI's CAN Up button;
#              all three run the same command.
#
#   RosBus  -- ros2_control (ros2_bus.py): steadywin_hardware owns can0 and
#              frames become joint commands, hardware services and parameters.
#
#   SimBus  -- a software rover. Models each steering motor as a rate-limited
#              position loop and each drive motor as a first-order speed loop,
#              and answers every read command in the protocol. Lets the GUI, the
#              kinematics, the bindings and the test bench be exercised with no
#              hardware attached.


@dataclass
class Frame:
    can_id: int
    data: bytes


class BusError(RuntimeError):
    pass


class CanLogger:
    """A candump-compatible trace of every frame this server sends or
    receives, so a reliability problem that only shows up on real hardware --
    an encoder drifting, a driver going quiet, a bus error -- has an actual
    record to look at afterwards instead of only this server's own summary of
    events.

    One line per frame, in the format `candump -L` writes and `canplayer`
    reads back:

        (1699999999.123456) can0 1C1#0102030405060708

    Writing happens on a background thread from a bounded queue: logging must
    never be the thing that makes a control tick late, so a frame is queued
    (a cheap, non-blocking put) from the hot path and the actual file write
    happens elsewhere. If the queue is ever full the frame is dropped and
    counted rather than blocking or growing without bound -- a gap in the log
    is far better than a stall in the control loop.
    """

    def __init__(self, iface_name: str = "can0"):
        self.iface_name = iface_name
        self.enabled = False
        self.path: Optional[str] = None
        self.frames = 0
        self.dropped = 0
        self._q: "queue.Queue[Optional[Tuple[float, int, bytes]]]" = queue.Queue(
            maxsize=20000)
        self._fh = None
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    def start(self, path: str) -> str:
        with self._lock:
            self._stop_locked()
            os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
            self._fh = open(path, "a", encoding="ascii", buffering=1)
            self.path = path
            self.frames = 0
            self.dropped = 0
            self.enabled = True
            self._thread = threading.Thread(target=self._run, name="can-log",
                                            daemon=True)
            self._thread.start()
            return path

    def stop(self):
        with self._lock:
            self._stop_locked()

    def _stop_locked(self):
        if not self.enabled:
            return
        self.enabled = False
        self._q.put_nowait(None)          # wake the writer so it can exit
        if self._thread:
            self._thread.join(timeout=2.0)
        self._thread = None
        if self._fh:
            try:
                self._fh.close()
            except Exception:  # noqa: BLE001
                pass
            self._fh = None

    def log(self, can_id: int, data: bytes):
        if not self.enabled:
            return
        try:
            self._q.put_nowait((time.time(), can_id, bytes(data)))
        except queue.Full:
            self.dropped += 1

    def _run(self):
        while True:
            item = self._q.get()
            if item is None:
                break
            ts, can_id, data = item
            try:
                self._fh.write(f"({ts:.6f}) {self.iface_name} "
                              f"{can_id:03X}#{data.hex().upper()}\n")
                self.frames += 1
            except Exception:  # noqa: BLE001
                pass

    def status(self) -> dict:
        return {"enabled": self.enabled, "path": self.path,
               "frames": self.frames, "dropped": self.dropped}


def is_tx_full(exc: BaseException) -> bool:
    """True for ENOBUFS -- "No buffer space available", errno 105.

    python-can wraps the OSError, so check the chain as well as the text.
    """
    seen = exc
    for _ in range(4):
        if seen is None:
            break
        if getattr(seen, "errno", None) == errno.ENOBUFS:
            return True
        seen = getattr(seen, "__cause__", None) or getattr(seen, "__context__", None)
    text = str(exc).lower()
    return "no buffer space" in text or "errno 105" in text or "error code 105" in text


def can_tx_queue_len(channel: str) -> Optional[int]:
    """The interface's transmit queue depth. SocketCAN ships a default of 10,
    which a burst of eight command frames can fill on its own."""
    try:
        with open(f"/sys/class/net/{channel}/tx_queue_len", encoding="utf-8") as f:
            return int(f.read().strip())
    except Exception:  # noqa: BLE001
        return None


class RealBus:
    """Kernel SocketCAN. Bitrate is a property of `ip link`, not of this object;
    bring the interface up before opening it."""

    def __init__(self, channel: str, bitrate: int):
        import can  # imported lazily so the simulator runs without python-can
        self.channel = channel
        self.bitrate = bitrate
        try:
            self._bus = can.interface.Bus(channel=channel, interface="socketcan",
                                          receive_own_messages=False)
        except Exception as e:  # noqa: BLE001 - surfaced to the UI as a string
            raise BusError(f"{channel} -> {e}") from e
        self._can = can
        self._lock = threading.Lock()
        self.tx_full = 0
        self.tx_dropped = 0
        # Set from can.tx_drop_on_full. With it on, a full queue is swallowed
        # here and never reaches the control loop as an exception.
        self.drop_on_full = True

    # A full socket buffer is not a failure, it is backpressure: the controller
    # is still retransmitting earlier frames. That happens constantly when a
    # node is not ACKing -- motor power cut by a kill switch, a bus wire off --
    # because CAN retransmits an unacknowledged frame forever.
    #
    # Retry briefly, then give up on the frame rather than raising. Dropping is
    # the right answer for every frame this server sends: commands are resent
    # on the next control tick and polls on the next poll tick, so a dropped
    # frame costs 20 ms of staleness, while a raised exception costs a log line
    # per frame and tells the operator nothing they can act on. The caller
    # still sees it happened through tx_full/tx_dropped.
    #
    # The timeout is deliberately short. While the bus is jammed every send
    # blocks for the full timeout, so a generous one drags the control loop
    # down to a crawl exactly when it most needs to keep running.
    TX_RETRIES = 2
    TX_TIMEOUT_S = 0.005
    TX_BACKOFF_S = 0.001

    def send(self, can_id: int, data: bytes) -> None:
        msg = self._can.Message(arbitration_id=can_id, data=data,
                                is_extended_id=False)
        with self._lock:
            for attempt in range(self.TX_RETRIES):
                try:
                    self._bus.send(msg, timeout=self.TX_TIMEOUT_S)
                    return
                except Exception as e:  # noqa: BLE001
                    if not is_tx_full(e):
                        raise
                    self.tx_full += 1
                    if attempt == self.TX_RETRIES - 1:
                        self.tx_dropped += 1
                        if not self.drop_on_full:
                            raise
                        return
                    time.sleep(self.TX_BACKOFF_S)

    def recv(self, timeout: float = 0.05) -> Optional[Frame]:
        msg = self._bus.recv(timeout=timeout)
        if msg is None or msg.is_error_frame:
            return None
        return Frame(msg.arbitration_id, bytes(msg.data))

    def shutdown(self) -> None:
        try:
            self._bus.shutdown()
        except Exception:
            pass

    def describe(self) -> str:
        return f"{self.channel} @ {self.bitrate} bps"


def open_bus(sim: bool, channel: str, bitrate: int, proto: Protocol,
             steer_ids, drive_ids, backend: str = "can", ros=None, cfg=None):
    if sim:
        from .sim import SimBus   # imported here: sim.py imports Frame from us
        return SimBus(proto, steer_ids, drive_ids)
    if backend == "ros2_control":
        # ros2_control owns can0 (steadywin_hardware); frames are translated
        # into joint commands / hardware services by RosBus.
        if ros is None:
            raise BusError("ros2_control backend without a ROS bridge")
        from .ros2_bus import RosBus
        return RosBus(proto, ros, steer_ids, drive_ids, cfg)
    return RealBus(channel, bitrate)
