"""The Block contract: every subsystem (camera, radar, GPS, ...) is a Block.

To add a subsystem: copy a block folder, fill in the methods below, and add an
instance to ``registry.py``. Nothing else in the app changes.

Rules:
 * Blocks read ``VehicleState`` (``on_state``) and send through
   ``ctx.commands``. They never open sockets and never bypass safety.
 * A block with its own data source (video stream, YOLO, serial port) starts a
   worker thread in ``start()`` and hands results to the UI with a Qt signal.
   It never touches widgets from that thread.
 * ``status = "planned"`` makes the app frame each widget the block returns
   with its title and "Not connected yet" (or draw a plain placeholder if the
   block returns nothing for its live slot).
 * New telemetry fields go in ``core/protocol.py`` and ``VehicleState`` only.
"""

from __future__ import annotations

from dataclasses import dataclass
from types import ModuleType
from typing import Literal

from PySide6.QtWidgets import QWidget

from sentinel_command.core.commands import CommandBus
from sentinel_command.core.events import Alert, EventLog
from sentinel_command.core.state import StateStore, VehicleState

Slot = Literal["main", "bottom_left", "bottom_right"]
Status = Literal["planned", "live"]


@dataclass
class BlockContext:
    commands: CommandBus
    events: EventLog
    settings: ModuleType
    store: StateStore


class Block:
    key: str = ""                      # "scope", "nav", "camera" ...
    title: str = ""
    status: Status = "planned"         # planned = placeholder drawn by the app
    live_slot: Slot | None = None      # where live_panel() goes on the Live page

    def __init__(self) -> None:
        self.ctx: BlockContext | None = None

    def start(self, ctx: BlockContext) -> None:
        """Called once at app start. Start worker threads / open devices here."""
        self.ctx = ctx

    def stop(self) -> None:
        """Called at app exit. Stop worker threads and release devices here."""

    def live_panel(self, parent: QWidget) -> QWidget | None:
        """Tile for the Live page slot ``live_slot``."""
        return None

    def page(self, parent: QWidget) -> QWidget | None:
        """Optional full page; gets its own sidebar entry."""
        return None

    def controls(self, parent: QWidget) -> QWidget | None:
        """Optional section in the controls window."""
        return None

    def on_state(self, state: VehicleState) -> None:
        """Called ~20 Hz on the UI thread with the latest snapshot."""

    def alerts(self, state: VehicleState) -> list[Alert]:
        """Alerts shown as chips in the status strip."""
        return []
