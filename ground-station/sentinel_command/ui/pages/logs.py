"""Logs and replay page.

Shows the in-memory EventLog live. Plug in later: a logging block that writes
events and telemetry to disk (poll ``EventLog.since()`` from a worker), and a
replay player that feeds recorded telemetry into a StateStore.
"""

from __future__ import annotations

from PySide6.QtGui import QFont
from PySide6.QtWidgets import QPlainTextEdit, QVBoxLayout, QWidget

from sentinel_command.core.events import EventLog
from sentinel_command.core.state import VehicleState
from sentinel_command.ui.widgets.placeholder import Tile


class LogsPage(QWidget):
    def __init__(self, events: EventLog, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.events = events
        self.next_index = 0
        self.view = QPlainTextEdit(self)
        self.view.setReadOnly(True)
        self.view.setMaximumBlockCount(5000)
        mono = QFont("Consolas")
        mono.setStyleHint(QFont.StyleHint.Monospace)
        self.view.setFont(mono)
        lay = QVBoxLayout(self)
        lay.addWidget(Tile("Event log (this session, in memory)", self.view, planned=False), 3)
        lay.addWidget(Tile("Recording to disk and replay", None, planned=True), 1)

    def on_state(self, _state: VehicleState) -> None:
        new = self.events.since(self.next_index)
        if new:
            self.next_index = new[-1].index + 1
            self.view.appendPlainText("\n".join(e.format() for e in new))
