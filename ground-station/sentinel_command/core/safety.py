"""Safety rules. Every outgoing control packet passes through ``Safety.gate``.

Rules (tested in tests/test_safety.py):
 1. All stop: mode 0, drive 0, one packet sent at once      (CommandBus.all_stop)
 2. Dead-man: drive only while a key is held AND the controls window has focus
 3. UI-alive watchdog: no ``ui_alive()`` tick for 300 ms -> link stops sending
 4. Viewing only: until Take control, only mode-0 heartbeat packets
 5. Link lost (no telemetry 500 ms): alert, drive zeroed, mode latched to stop
 6. On exit: three explicit stop packets, then the socket closes (Link.stop)

Blocks never talk to Safety directly; they go through ``CommandBus``, which
calls ``gate()`` on every packet, so later blocks cannot bypass these rules.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable

from sentinel_command import settings
from sentinel_command.core import protocol as p
from sentinel_command.core.events import EventLog


class Safety:
    def __init__(self, events: EventLog, *,
                 ui_alive_timeout_s: float = settings.UI_ALIVE_TIMEOUT_S,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._events = events
        self._clock = clock
        self._ui_timeout = ui_alive_timeout_s
        self._lock = threading.Lock()
        self._last_ui_tick = -math.inf
        self._ui_was_alive = False
        self._ui_ever_alive = False
        self._link_was_ok = False
        self.has_control = False          # rule 4
        self.deadman_held = False         # rule 2: a drive key is held
        self.controls_focused = False     # rule 2: controls window active, not minimised

    # --- rule 3 -------------------------------------------------------------------
    def ui_alive(self) -> None:
        """Called by the UI every frame."""
        with self._lock:
            self._last_ui_tick = self._clock()

    def ui_is_alive(self, now: float | None = None) -> bool:
        now = self._clock() if now is None else now
        with self._lock:
            alive = now - self._last_ui_tick < self._ui_timeout
            was, ever = self._ui_was_alive, self._ui_ever_alive
            self._ui_was_alive = alive
            self._ui_ever_alive = ever or alive
        if was and not alive:
            self._events.alert("safety", "UI not responding: control stream paused")
        elif alive and not was and ever:
            self._events.info("safety", "UI responding again: control stream resumed")
        return alive

    # --- rule 2 -------------------------------------------------------------------
    def set_deadman(self, held: bool, focused: bool) -> None:
        with self._lock:
            self.deadman_held, self.controls_focused = held, focused

    def deadman_ok(self) -> bool:
        with self._lock:
            return self.deadman_held and self.controls_focused

    # --- rule 4 -------------------------------------------------------------------
    def grant_control(self) -> None:
        with self._lock:
            self.has_control = True

    # --- rule 5 -------------------------------------------------------------------
    def link_lost_edge(self, link_ok: bool) -> bool:
        """True exactly once when the link goes from OK to lost."""
        with self._lock:
            lost = self._link_was_ok and not link_ok
            self._link_was_ok = link_ok
        if lost:
            self._events.alert("safety", "Link lost: no telemetry for 500 ms, drive zeroed, mode set to Stop")
        return lost

    # --- the gate -------------------------------------------------------------------
    def gate(self, pkt: p.ControlPacket, link_ok: bool) -> p.ControlPacket:
        """Return the packet that is actually allowed on the wire."""
        with self._lock:
            has_control = self.has_control
            deadman = self.deadman_held and self.controls_focused
        if not has_control:
            return p.ControlPacket(seq=pkt.seq)       # mode 0, no motion, no door, no flags
        out = p.ControlPacket(pkt.seq, pkt.mode, pkt.left, pkt.right, pkt.door, pkt.flags)
        if not deadman or not link_ok or out.mode != p.Mode.MANUAL:
            out.left = out.right = 0
        out.left, out.right = p.clamp_drive(out.left), p.clamp_drive(out.right)
        return out
