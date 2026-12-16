"""Battery block (live): voltage readout, history plot and battery alerts.

Reads ``state.battery_mv`` and the low / critical fault bits from telemetry.
Extension point: per-cell voltages or current would be new telemetry fields
(protocol.py + VehicleState) shown on this page.
"""

from __future__ import annotations

import numpy as np
from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QLabel, QProgressBar, QVBoxLayout, QWidget

from sentinel_command.blocks.base import Block
from sentinel_command.core import protocol as p
from sentinel_command.core.events import Alert
from sentinel_command.core.state import VehicleState

FULL_V, EMPTY_V = 8.4, 6.4
HISTORY = 600   # samples at UI rate (~30 s)


class HistoryPlot(QWidget):
    def __init__(self, low_v: float, crit_v: float, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.data = np.full(HISTORY, np.nan)
        self.low_v, self.crit_v = low_v, crit_v
        self.setMinimumHeight(140)

    def push(self, v: float) -> None:
        self.data = np.roll(self.data, -1)
        self.data[-1] = v
        if self.isVisible():
            self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        qp = QPainter(self)
        qp.setRenderHint(QPainter.RenderHint.Antialiasing)
        qp.fillRect(self.rect(), QColor("#0b0d10"))
        lo, hi = 6.0, 8.6
        h, w = self.height(), self.width()

        def y(v: float) -> float:
            return h - (v - lo) / (hi - lo) * h

        for v, col in ((self.low_v, "#e3b341"), (self.crit_v, "#f85149")):
            qp.setPen(QPen(QColor(col), 1, Qt.PenStyle.DashLine))
            qp.drawLine(QPointF(0, y(v)), QPointF(w, y(v)))
        valid = ~np.isnan(self.data)
        if valid.any():
            xs = np.linspace(0, w, HISTORY)[valid]
            ys = h - (self.data[valid] - lo) / (hi - lo) * h
            qp.setPen(QPen(QColor("#58a6ff"), 1.5))
            qp.drawPolyline(QPolygonF([QPointF(float(a), float(b)) for a, b in zip(xs, ys)]))
        qp.end()


class BatteryBlock(Block):
    key = "battery"
    title = "Battery"
    status = "live"
    live_slot = None

    def page(self, parent: QWidget) -> QWidget:
        s = self.ctx.settings if self.ctx else None
        low = s.LOW_BATTERY_V if s else 7.0
        crit = s.CRITICAL_BATTERY_V if s else 6.4
        w = QWidget(parent)
        lay = QVBoxLayout(w)
        self.big = QLabel("-- V", w)
        f = QFont()
        f.setPointSize(28)
        f.setBold(True)
        self.big.setFont(f)
        self.bar = QProgressBar(w)
        self.bar.setRange(0, 100)
        self.plot = HistoryPlot(low, crit, w)
        lay.addWidget(self.big)
        lay.addWidget(self.bar)
        lay.addWidget(QLabel(f"Low below {low:.1f} V, critical (motors stop) below {crit:.1f} V", w))
        lay.addWidget(self.plot, 1)
        return w

    def on_state(self, state: VehicleState) -> None:
        if not hasattr(self, "big") or not state.has_telemetry:
            return
        v = state.battery_v
        self.big.setText(f"{v:.2f} V")
        self.bar.setValue(int(max(0.0, min(1.0, (v - EMPTY_V) / (FULL_V - EMPTY_V))) * 100))
        self.plot.push(v)

    def alerts(self, state: VehicleState) -> list[Alert]:
        if not state.has_telemetry:
            return []
        if state.has_fault(p.FAULT_CRITICAL_BATTERY):
            return [Alert("Critical battery", "alert")]
        if state.has_fault(p.FAULT_LOW_BATTERY):
            return [Alert("Low battery", "warn")]
        return []
