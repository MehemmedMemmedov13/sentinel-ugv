"""Scope block (planned): radar + sonar + lidar top-down view.

Plug in later:
 * ``on_state()``: read ``state.radar`` (x_mm, y_mm, speed_cms), the sonar and
   lidar ranges, and pass them to ``ScopeView.set_returns``.
 * Extra radar fields (more targets, SNR) go in ``core/protocol.py`` and
   ``VehicleState`` first.
 * Flip ``status`` to "live" when the radar parsing on the vehicle is done.
"""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QWidget

from sentinel_command.blocks.base import Block

RINGS_M = (0.5, 1.0, 1.5)
FOV_DEG = 60.0


class ScopeView(QWidget):
    """Top-down scope: Sentinel at the bottom centre, range rings, +/-60 deg FOV."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.points: list[tuple[float, float]] = []   # (x_m right, y_m forward)
        self.setMinimumSize(160, 120)

    def set_returns(self, points: list[tuple[float, float]]) -> None:
        """Plot targets in metres relative to the vehicle (x right, y forward)."""
        self.points = points
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802
        qp = QPainter(self)
        qp.setRenderHint(QPainter.RenderHint.Antialiasing)
        qp.fillRect(self.rect(), QColor("#0b0d10"))
        margin = 18
        origin = QPointF(self.width() / 2, self.height() - margin)
        scale = min((self.height() - 2 * margin) / RINGS_M[-1], (self.width() / 2 - margin) / RINGS_M[-1])
        qp.setFont(QFont("Consolas", 8))
        for r in RINGS_M:
            pr = r * scale
            qp.setPen(QPen(QColor("#24476b"), 1))
            qp.drawArc(QRectF(origin.x() - pr, origin.y() - pr, 2 * pr, 2 * pr), 0, 180 * 16)
            qp.setPen(QColor("#4d6f91"))
            qp.drawText(QPointF(origin.x() + 3, origin.y() - pr + 11), f"{r:g} m")
        qp.setPen(QPen(QColor("#3a6d4f"), 1, Qt.PenStyle.DashLine))
        for sign in (-1, 1):
            a = math.radians(90 - sign * FOV_DEG)
            end = QPointF(origin.x() + math.cos(a) * RINGS_M[-1] * scale,
                          origin.y() - math.sin(a) * RINGS_M[-1] * scale)
            qp.drawLine(origin, end)
        # Sentinel outline (~0.2 x 0.25 m)
        w, h = 0.20 * scale, 0.25 * scale
        qp.setPen(QPen(QColor("#c9d4df"), 1.5))
        qp.drawRect(QRectF(origin.x() - w / 2, origin.y() - h / 2, w, h))
        qp.setPen(Qt.PenStyle.NoPen)
        qp.setBrush(QColor("#ff5f56"))
        for x, y in self.points:
            qp.drawEllipse(QPointF(origin.x() + x * scale, origin.y() - y * scale), 4, 4)
        qp.end()


class ScopeBlock(Block):
    key = "scope"
    title = "Radar, sonar, lidar"
    status = "planned"
    live_slot = "bottom_left"

    def live_panel(self, parent: QWidget) -> QWidget:
        self.view = ScopeView(parent)
        return self.view
