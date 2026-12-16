"""CameraView draws YOLO boxes in the right place, scaled with the frame."""

from __future__ import annotations

from PySide6.QtCore import QRectF
from PySide6.QtGui import QColor, QImage

from sentinel_command.blocks.camera.block import CameraView, box_color


def _render(view: CameraView) -> QImage:
    return view.grab().toImage().convertToFormat(QImage.Format.Format_RGB32)


def _close(a: QColor, b: QColor, tol: int = 40) -> bool:
    return all(abs(x - y) <= tol for x, y in zip(a.getRgb()[:3], b.getRgb()[:3]))


def test_boxes_drawn_and_scaled(qtbot) -> None:
    view = CameraView()
    qtbot.addWidget(view)
    view.resize(640, 480)                       # frame 320x240 is drawn at 2x
    frame = QImage(320, 240, QImage.Format.Format_RGB32)
    frame.fill(QColor("#404040"))
    view.set_frame(frame, 25.0)
    view.set_detections([(QRectF(100, 60, 80, 100), "person", 0.91)])
    img = _render(view)

    red = box_color("person")
    # left edge of the box at x = 200 (100 * 2), halfway down the box (y = 120 + 100)
    assert _close(img.pixelColor(200, 220), red)
    # inside the box stays the frame colour (boxes are outlines)
    assert _close(img.pixelColor(280, 220), QColor("#404040"))

    view.show_boxes = False
    assert _close(_render(view).pixelColor(200, 220), QColor("#404040"))


def test_clear_drops_boxes(qtbot) -> None:
    view = CameraView()
    qtbot.addWidget(view)
    view.resize(320, 240)
    frame = QImage(320, 240, QImage.Format.Format_RGB32)
    frame.fill(QColor("#404040"))
    view.set_frame(frame, 25.0)
    view.set_detections([(QRectF(10, 10, 50, 50), "car", 0.8)])
    view.clear()
    assert view.frame is None and view.detections == []
