"""Diagnostics page: every raw VehicleState field and the packet counters, live."""

from __future__ import annotations

import dataclasses
import math

from PySide6.QtGui import QFont
from PySide6.QtWidgets import QHeaderView, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget

from sentinel_command.core import protocol as p
from sentinel_command.core.state import VehicleState

EXTRA_ROWS = ["battery_v", "fault_names"]


def _fmt(name: str, state: VehicleState) -> str:
    if name == "battery_v":
        return f"{state.battery_v:.3f}"
    if name == "fault_names":
        return ", ".join(p.fault_names(state.fault_flags)) or "-"
    v = getattr(state, name)
    if name == "fault_flags":
        return f"0x{v:04X}"
    if name == "link_age_s":
        return "-" if math.isinf(v) else f"{v * 1000:.0f} ms"
    if name == "radar":
        return "  ".join(f"({t.x_mm},{t.y_mm},{t.speed_cms})" for t in v) or "-"
    return str(v)


class DiagnosticsPage(QWidget):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.names = [f.name for f in dataclasses.fields(VehicleState)] + EXTRA_ROWS
        self.table = QTableWidget(len(self.names), 2, self)
        self.table.setHorizontalHeaderLabels(["Field", "Value"])
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        mono = QFont("Consolas")
        mono.setStyleHint(QFont.StyleHint.Monospace)
        for row, name in enumerate(self.names):
            self.table.setItem(row, 0, QTableWidgetItem(name))
            item = QTableWidgetItem("-")
            item.setFont(mono)
            self.table.setItem(row, 1, item)
        self.table.resizeColumnToContents(0)
        lay = QVBoxLayout(self)
        lay.addWidget(self.table)

    def value(self, name: str) -> str:
        return self.table.item(self.names.index(name), 1).text()

    def on_state(self, state: VehicleState) -> None:
        if not self.isVisible():
            return
        for row, name in enumerate(self.names):
            self.table.item(row, 1).setText(_fmt(name, state))
