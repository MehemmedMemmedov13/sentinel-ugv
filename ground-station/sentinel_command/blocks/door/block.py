"""Door block (live): Open / Close commands and the door state from telemetry.

Sends through ``ctx.commands.door()`` (repeated 6 packets by the CommandBus,
blocked by Safety while viewing only). The state shown comes from telemetry.
"""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QWidget

from sentinel_command.blocks.base import Block
from sentinel_command.core import protocol as p
from sentinel_command.core.state import VehicleState

DOOR_TEXT = {
    p.DoorState.CLOSED: "closed",
    p.DoorState.OPENING: "opening",
    p.DoorState.OPEN: "open",
    p.DoorState.CLOSING: "closing",
    p.DoorState.UNKNOWN: "unknown",
}


def door_text(state: VehicleState) -> str:
    if not state.has_telemetry:
        return "unknown"
    try:
        return DOOR_TEXT[p.DoorState(state.door_state)]
    except ValueError:
        return f"? ({state.door_state})"


class DoorBlock(Block):
    key = "door"
    title = "Door"
    status = "live"
    live_slot = None

    def controls(self, parent: QWidget) -> QWidget:
        w = QWidget(parent)
        lay = QHBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        for text, cmd in (("Open", p.DoorCmd.OPEN), ("Close", p.DoorCmd.CLOSE)):
            b = QPushButton(text, w)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.clicked.connect(lambda _=False, c=cmd: self.ctx and self.ctx.commands.door(c))
            lay.addWidget(b)
        self.state_label = QLabel("Door: unknown", w)
        self.state_label.setMinimumWidth(120)
        lay.addWidget(self.state_label, 1)
        return w

    def on_state(self, state: VehicleState) -> None:
        if hasattr(self, "state_label"):
            self.state_label.setText(f"Door: {door_text(state)}")
