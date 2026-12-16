"""Local metric map (QPainter, no tiles, works offline).

North-up grid centred on home (or on the first fix while there is no home),
auto-scaled to 1/2/5/10/20/50 m per division, scale bar, home marker with the
RTH_ARRIVE_M arrival circle, robot arrow along the compass heading, accuracy
circle max(2.5, 2.5 x HDOP) m, trail, dashed line to home with distance and
bearing. Heading-up toggle; mouse wheel zooms; double-click recentres (auto).

Extension point (later): an OSM tile background drawn under ``_draw_grid``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QMouseEvent, QPainter, QPainterPath, QPen, QPolygonF, QWheelEvent
from PySide6.QtWidgets import QWidget

from sentinel_command import settings

AMBER = QColor("#f2a93b")


@dataclass
class MapData:
    """Everything the map draws, in metres East/North of the map centre."""

    robot: tuple[float, float] | None = None
    heading_deg: float | None = None
    accuracy_m: float | None = None
    trail: list[tuple[float, float]] = field(default_factory=list)
    home_set: bool = False                      # the centre is home (else: first fix)
    home_label: str = "home"
    home_dist_bearing: tuple[float, float] | None = None
    simulated: bool = False
    fix_text: str = "No fix"
    rth_state: str = "idle"


def pick_scale(extent_m: float, divisions: float = 4.0) -> float:
    """Smallest metres-per-division from NAV_MAP_SCALES_M showing ``extent_m``
    within ``divisions`` divisions from the centre."""
    for s in settings.NAV_MAP_SCALES_M:
        if extent_m <= s * divisions:
            return float(s)
    return float(settings.NAV_MAP_SCALES_M[-1])


class NavMapView(QWidget):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.data = MapData()
        self.heading_up = False
        self.zoom_steps = 0                       # wheel: + zooms in, - zooms out; 0 = auto
        self.setMinimumSize(160, 120)
        self.setMouseTracking(False)

    # --- API -----------------------------------------------------------------------------
    def set_data(self, data: MapData) -> None:
        self.data = data
        self.update()

    def set_heading_up(self, on: bool) -> None:
        self.heading_up = on
        self.update()

    def recentre(self) -> None:
        self.zoom_steps = 0
        self.update()

    # --- geometry ------------------------------------------------------------------------
    def metres_per_division(self) -> float:
        d = self.data
        extent = 5.0
        if d.robot is not None:
            extent = max(extent, math.hypot(*d.robot) + (d.accuracy_m or 0))
        scales = [float(s) for s in settings.NAV_MAP_SCALES_M]
        i = scales.index(pick_scale(extent * 1.15)) - self.zoom_steps
        i = max(0, min(len(scales) - 1, i))
        return float(scales[i])

    def _rotation(self) -> float:
        """Degrees to rotate the world so that up = heading (heading-up mode)."""
        if self.heading_up and self.data.heading_deg is not None:
            return -self.data.heading_deg
        return 0.0

    def to_px(self, e: float, n: float, px_per_m: float) -> QPointF:
        rot = math.radians(self._rotation())
        x = e * math.cos(rot) + n * math.sin(rot)
        y = -e * math.sin(rot) + n * math.cos(rot)
        return QPointF(self.width() / 2 + x * px_per_m, self.height() / 2 - y * px_per_m)

    # --- events ----------------------------------------------------------------------------
    def wheelEvent(self, event: QWheelEvent) -> None:  # noqa: N802
        self.zoom_steps += 1 if event.angleDelta().y() > 0 else -1
        self.zoom_steps = max(-5, min(5, self.zoom_steps))
        self.update()

    def mouseDoubleClickEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        self.recentre()

    # --- painting ----------------------------------------------------------------------------
    def paintEvent(self, _event) -> None:  # noqa: N802
        qp = QPainter(self)
        qp.setRenderHint(QPainter.RenderHint.Antialiasing)
        qp.fillRect(self.rect(), QColor("#0b0d10"))
        d = self.data
        mpd = self.metres_per_division()
        div_px = min(self.width(), self.height()) / 9.0
        ppm = div_px / mpd
        self._draw_grid(qp, div_px)
        self._draw_home(qp, ppm)
        self._draw_trail(qp, ppm)
        if d.robot is not None:
            self._draw_home_line(qp, ppm)
            self._draw_robot(qp, ppm)
        self._draw_overlay(qp, mpd, div_px)
        qp.end()

    def _draw_grid(self, qp: QPainter, div_px: float) -> None:
        qp.save()
        qp.translate(self.width() / 2, self.height() / 2)
        qp.rotate(-self._rotation())
        qp.setPen(QPen(QColor("#1b2733"), 1))
        r = math.hypot(self.width(), self.height())
        k = int(r / div_px) + 1
        for i in range(-k, k + 1):
            qp.drawLine(QPointF(i * div_px, -r), QPointF(i * div_px, r))
            qp.drawLine(QPointF(-r, i * div_px), QPointF(r, i * div_px))
        qp.restore()

    def _draw_home(self, qp: QPainter, ppm: float) -> None:
        c = QPointF(self.width() / 2, self.height() / 2)
        color = QColor("#e3b341") if self.data.home_set else QColor("#5a636e")
        qp.setBrush(Qt.BrushStyle.NoBrush)
        qp.setPen(QPen(color, 1, Qt.PenStyle.DashLine))
        r = settings.RTH_ARRIVE_M * ppm
        if self.data.home_set:
            qp.drawEllipse(c, r, r)                                    # arrival circle
        qp.setPen(QPen(color, 2))
        qp.drawEllipse(c, 6, 6)
        qp.setFont(QFont("Consolas", 8))
        qp.drawText(QRectF(c.x() + 9, c.y() - 8, 120, 16), Qt.AlignmentFlag.AlignVCenter,
                    "H" if self.data.home_set else "first fix")

    def _draw_trail(self, qp: QPainter, ppm: float) -> None:
        pts = self.data.trail
        if len(pts) < 2:
            return
        path = QPainterPath(self.to_px(*pts[0], ppm))
        for e, n in pts[1:]:
            path.lineTo(self.to_px(e, n, ppm))
        qp.setPen(QPen(QColor(88, 166, 255, 110), 1.5))
        qp.setBrush(Qt.BrushStyle.NoBrush)
        qp.drawPath(path)

    def _draw_home_line(self, qp: QPainter, ppm: float) -> None:
        d = self.data
        if not d.home_set or d.home_dist_bearing is None:
            return
        rp = self.to_px(*d.robot, ppm)  # type: ignore[misc]
        hp = QPointF(self.width() / 2, self.height() / 2)
        qp.setPen(QPen(QColor("#e3b341"), 1, Qt.PenStyle.DashLine))
        qp.drawLine(rp, hp)
        dist, brg = d.home_dist_bearing
        mid = (rp + hp) / 2
        qp.setFont(QFont("Consolas", 8))
        qp.setPen(QColor("#e3b341"))
        qp.drawText(QPointF(mid.x() + 6, mid.y() - 4), f"{dist:.1f} m @ {brg:.0f}°")

    def _draw_robot(self, qp: QPainter, ppm: float) -> None:
        d = self.data
        p = self.to_px(*d.robot, ppm)  # type: ignore[misc]
        if d.accuracy_m:
            r = d.accuracy_m * ppm
            qp.setPen(QPen(QColor(88, 166, 255, 90), 1))
            qp.setBrush(QColor(88, 166, 255, 35))
            qp.drawEllipse(p, r, r)
        qp.setPen(QPen(QColor("#0b0d10"), 1))
        qp.setBrush(QColor("#58a6ff"))
        if d.heading_deg is None:
            qp.drawEllipse(p, 6, 6)                                   # no compass: a dot, no arrow
            return
        a = math.radians(d.heading_deg + self._rotation())
        tip = QPointF(p.x() + 13 * math.sin(a), p.y() - 13 * math.cos(a))
        left = QPointF(p.x() + 8 * math.sin(a - 2.5), p.y() - 8 * math.cos(a - 2.5))
        right = QPointF(p.x() + 8 * math.sin(a + 2.5), p.y() - 8 * math.cos(a + 2.5))
        qp.drawPolygon(QPolygonF([tip, left, p, right]))

    def _draw_overlay(self, qp: QPainter, mpd: float, div_px: float) -> None:
        d = self.data
        qp.setFont(QFont("Consolas", 9))
        y = 16
        if d.simulated:
            qp.setPen(AMBER)
            qp.drawText(8, y, "SIMULATED NAV")
            y += 16
        qp.setPen(QColor("#8fa3b8"))
        qp.drawText(8, y, d.fix_text)
        y += 16
        qp.drawText(8, y, "Heading --" if d.heading_deg is None else f"Heading {d.heading_deg:.0f}°")
        # north arrow (top right)
        cx, cy = self.width() - 18, 22
        a = math.radians(self._rotation())
        qp.setPen(QPen(QColor("#c9d4df"), 1.5))
        qp.drawLine(QPointF(cx, cy), QPointF(cx + 10 * math.sin(a), cy - 10 * math.cos(a)))
        qp.drawText(QPointF(cx - 4 + 16 * math.sin(a), cy + 4 - 16 * math.cos(a)), "N")
        # scale bar (bottom left)
        x0, y0 = 10, self.height() - 12
        qp.setPen(QPen(QColor("#c9d4df"), 2))
        qp.drawLine(QPointF(x0, y0), QPointF(x0 + div_px, y0))
        qp.drawLine(QPointF(x0, y0 - 4), QPointF(x0, y0 + 2))
        qp.drawLine(QPointF(x0 + div_px, y0 - 4), QPointF(x0 + div_px, y0 + 2))
        qp.drawText(QPointF(x0 + div_px + 6, y0 + 4),
                    f"{mpd:g} m" + ("  (heading-up)" if self.heading_up else "")
                    + ("  zoom" if self.zoom_steps else ""))
        if d.robot is None:
            qp.setPen(QColor("#5a636e"))
            f = QFont(qp.font())
            f.setPointSize(13)
            qp.setFont(f)
            qp.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "No fix")
