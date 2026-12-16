"""CommandBus: the only way to send anything to the vehicle.

The bus holds the operator's *desired* control state. The link's TX thread
calls ``build_packet()`` 30 times a second; every packet passes through
``Safety.gate`` before it reaches the wire. Every call is logged to the
EventLog. Door and flag commands repeat for ``REPEAT_PACKETS`` packets, then clear.

Extension point: a new command (e.g. a pan/tilt servo) becomes a new method
here plus a new ICD field in ``protocol.py``; blocks call it via ``ctx.commands``.
"""

from __future__ import annotations

import threading
from collections.abc import Callable

from sentinel_command import settings
from sentinel_command.core import protocol as p
from sentinel_command.core.events import EventLog
from sentinel_command.core.safety import Safety
from sentinel_command.core.state import StateStore

Sender = Callable[[p.ControlPacket], None]

MODE_NAMES = {p.Mode.STOP: "Stop", p.Mode.MANUAL: "Manual", p.Mode.RETURN_HOME: "Return home"}


class CommandBus:
    def __init__(self, store: StateStore, safety: Safety, events: EventLog,
                 repeat: int = settings.REPEAT_PACKETS) -> None:
        self._store = store
        self._safety = safety
        self._events = events
        self._repeat = repeat
        self._lock = threading.RLock()
        self._sender: Sender | None = None
        self._seq = 0
        self._mode = p.Mode.STOP
        self._left = 0
        self._right = 0
        self._door = p.DoorCmd.HOLD
        self._door_left = 0
        self._flags_left: dict[int, int] = {}

    def attach_sender(self, sender: Sender | None) -> None:
        """The link registers its immediate-send function here (for All stop)."""
        self._sender = sender

    # --- read-only views ------------------------------------------------------------
    @property
    def mode(self) -> int:
        with self._lock:
            return self._mode

    @property
    def has_control(self) -> bool:
        return self._safety.has_control

    @property
    def safety(self) -> Safety:
        return self._safety

    def _need_control(self, what: str) -> bool:
        if self._safety.has_control:
            return True
        self._events.warn("command", f"{what} ignored: viewing only, press Take control first")
        return False

    # --- commands ---------------------------------------------------------------------
    def set_drive(self, left: int, right: int) -> None:
        left, right = p.clamp_drive(left), p.clamp_drive(right)
        with self._lock:
            changed = (left, right) != (self._left, self._right)
            self._left, self._right = left, right
        if changed:
            self._events.info("command", f"drive {left:+5d} {right:+5d}")

    def set_mode(self, mode: int) -> None:
        mode = p.Mode(mode)
        if not self._need_control(f"Mode {MODE_NAMES[mode]}"):
            return
        with self._lock:
            self._mode = mode
            if mode != p.Mode.MANUAL:
                self._left = self._right = 0
        self._events.info("command", f"mode {MODE_NAMES[mode]}")

    def door(self, cmd: int) -> None:
        cmd = p.DoorCmd(cmd)
        if cmd == p.DoorCmd.HOLD or not self._need_control(f"Door {cmd.name.lower()}"):
            return
        with self._lock:
            self._door, self._door_left = cmd, self._repeat
        self._events.info("command", f"door {cmd.name.lower()}")

    def set_home(self) -> None:
        if not self._need_control("Set home"):
            return
        with self._lock:
            self._flags_left[p.FLAG_SET_HOME] = self._repeat
        self._events.info("command", "set home")

    def take_control(self) -> None:
        self._safety.grant_control()
        with self._lock:
            self._flags_left[p.FLAG_TAKE_CONTROL] = self._repeat
        self._events.info("command", "take control")

    def all_stop(self, reason: str = "operator") -> None:
        """Rule 1: mode 0, drive 0, and one packet out immediately."""
        with self._lock:
            self._mode = p.Mode.STOP
            self._left = self._right = 0
        self._events.alert("command", f"ALL STOP ({reason})")
        pkt = self.build_packet(force=True)
        if pkt is not None and self._sender is not None:
            self._sender(pkt)

    # --- used by the link -------------------------------------------------------------
    def build_packet(self, now: float | None = None, force: bool = False) -> p.ControlPacket | None:
        """Next control packet, or None when the UI watchdog says stop sending.

        ``force`` skips the UI-alive check (used for All stop)."""
        link_ok = self._store.link_ok(now)
        if self._safety.link_lost_edge(link_ok):
            with self._lock:
                self._mode = p.Mode.STOP
                self._left = self._right = 0
        if not force and not self._safety.ui_is_alive(now):
            return None
        with self._lock:
            flags = 0
            for bit, left in list(self._flags_left.items()):
                flags |= bit
                if left <= 1:
                    del self._flags_left[bit]
                else:
                    self._flags_left[bit] = left - 1
            door = self._door if self._door_left > 0 else p.DoorCmd.HOLD
            self._door_left = max(0, self._door_left - 1)
            raw = p.ControlPacket(self._seq, self._mode, self._left, self._right, door, flags)
            self._seq = (self._seq + 1) & 0xFFFF
        return self._safety.gate(raw, link_ok)

    def stop_packet(self) -> p.ControlPacket:
        """An explicit stop packet (mode 0, no motion), used on exit."""
        with self._lock:
            pkt = p.ControlPacket(seq=self._seq)
            self._seq = (self._seq + 1) & 0xFFFF
        return pkt
