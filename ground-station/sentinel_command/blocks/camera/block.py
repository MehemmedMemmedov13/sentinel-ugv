"""Camera block (live): video + YOLO detections in the Live page main slot.

Data flow (no queues anywhere, see pipeline.py):
  FrameSource (sources.py) -> Pipeline reader/detector threads (pipeline.py)
  -> CameraWorker Qt signals (worker.py) -> _UiReceiver on the UI thread -> CameraView

Detections are ADVISORY ONLY: this block shows boxes and raises alert chips.
It never calls ``ctx.commands`` (no drive, mode or door) and never touches
``core/safety.py``; the hard stops stay on the vehicle.

Camera health comes from this block's own stream state ("Camera lost"); the
vehicle's FAULT_CAMERA_MISSING bit is ignored because the ESP32-S3 cannot see
the ESP32-CAM.

Extension points: a new camera type -> ``sources.py``; a fine-tuned model ->
``models/choice.json``; new advisory alerts -> ``CameraBlock.alerts``.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from PySide6.QtCore import QObject, QRectF, QSettings, Qt, Slot
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen
from PySide6.QtWidgets import QCheckBox, QHBoxLayout, QLabel, QSlider, QVBoxLayout, QWidget

from sentinel_command import settings
from sentinel_command.blocks.base import Block, BlockContext
from sentinel_command.core.events import Alert
from sentinel_command.core.state import VehicleState


# One colour per class id (cycled); people get the first, most visible colour.
BOX_COLORS = ["#ff4d4f", "#36cfc9", "#ffc53d", "#73d13d", "#597ef7", "#f759ab", "#ff9c6e", "#bae637"]


def box_color(label: str) -> QColor:
    """Stable colour for a class label ("person" is always red)."""
    if label == "person":
        return QColor(BOX_COLORS[0])
    return QColor(BOX_COLORS[1 + sum(map(ord, label)) % (len(BOX_COLORS) - 1)])


class CameraView(QWidget):
    """Dark frame showing the latest video frame with YOLO boxes on top, or "No video"."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.frame: QImage | None = None
        self.fps = 0.0
        self.detections: list[tuple[QRectF, str, float]] = []
        self.show_boxes = True
        self.setMinimumSize(200, 120)

    def set_frame(self, image: QImage, fps: float) -> None:
        """Slot for the video worker's frame signal."""
        self.frame, self.fps = image, fps
        self.update()

    def set_detections(self, dets: list[tuple[QRectF, str, float]]) -> None:
        """Slot for YOLO results: (box in frame pixels, label, confidence)."""
        self.detections = dets
        self.update()

    def clear(self) -> None:
        """Back to "No video" (stream lost): drop the frame and its boxes."""
        self.frame, self.fps, self.detections = None, 0.0, []
        self.update()

    def frame_rect(self) -> QRectF:
        """Where the frame is drawn inside the widget (aspect ratio kept, centred)."""
        if self.frame is None or self.frame.isNull():
            return QRectF()
        fw, fh = self.frame.width(), self.frame.height()
        k = min(self.width() / fw, self.height() / fh)
        w, h = fw * k, fh * k
        return QRectF((self.width() - w) / 2, (self.height() - h) / 2, w, h)

    def paintEvent(self, _event) -> None:  # noqa: N802
        qp = QPainter(self)
        qp.fillRect(self.rect(), QColor("#0b0d10"))
        if self.frame is not None and not self.frame.isNull():
            target = self.frame_rect()
            qp.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            qp.drawImage(target, self.frame)
            if self.show_boxes:
                self._draw_boxes(qp, target)
        else:
            qp.setPen(QColor("#5a636e"))
            f = QFont(qp.font())
            f.setPointSize(16)
            qp.setFont(f)
            qp.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "No video")
        qp.setFont(QFont("Consolas", 9))
        qp.setPen(QColor("#8fa3b8"))
        qp.drawText(8, 16, f"{self.fps:.0f} fps")
        qp.end()

    def _draw_boxes(self, qp: QPainter, target: QRectF) -> None:
        """Map boxes from frame pixels to the drawn frame and paint box + label."""
        assert self.frame is not None
        sx, sy = target.width() / self.frame.width(), target.height() / self.frame.height()
        font = QFont("Consolas", 9)
        font.setBold(True)
        qp.setFont(font)
        fm = qp.fontMetrics()
        for box, label, conf in self.detections:
            r = QRectF(target.x() + box.x() * sx, target.y() + box.y() * sy,
                       box.width() * sx, box.height() * sy).intersected(target)
            if r.isEmpty():
                continue
            color = box_color(label)
            qp.setPen(QPen(color, 2))
            qp.setBrush(Qt.BrushStyle.NoBrush)
            qp.drawRect(r)
            text = f"{label} {conf:.0%}"
            tw, th = fm.horizontalAdvance(text) + 6, fm.height() + 2
            ty = r.top() - th if r.top() - th >= target.top() else r.top()   # above the box, or inside if no room
            tag = QRectF(r.left(), ty, tw, th)
            qp.fillRect(tag, color)
            qp.setPen(QColor("#0b0d10"))
            qp.drawText(tag, Qt.AlignmentFlag.AlignCenter, text)


def shiboken_valid(obj: Any) -> bool:
    """False when Qt already deleted the C++ side of a widget."""
    import shiboken6

    return shiboken6.isValid(obj)


def _as_bool(v: Any, default: bool) -> bool:
    if v is None:
        return default
    if isinstance(v, str):
        return v.lower() in ("1", "true", "yes")
    return bool(v)


def status_line(st: dict[str, Any]) -> str:
    """e.g. "cam 18 fps · yolo 18 fps · 11.6 ms · yolo26x (TensorRT)"."""
    parts = [f"cam {st.get('cam_fps', 0):.0f} fps"]
    if not st.get("yolo_enabled", True):
        parts.append("YOLO off")
    elif st.get("yolo_ready"):
        parts += [f"yolo {st.get('yolo_fps', 0):.0f} fps", f"{st.get('infer_ms', 0):.1f} ms", st.get("model", "")]
    elif st.get("yolo_loading"):
        parts.append("loading YOLO model...")
    elif st.get("yolo_error"):
        parts.append("YOLO unavailable")
    return " · ".join(p for p in parts if p)


class _UiReceiver(QObject):
    """Lives on the UI thread so the worker's signals arrive as queued calls."""

    def __init__(self, block: CameraBlock) -> None:
        super().__init__()
        self.block = block

    @Slot(QImage, list, float)
    def on_frame(self, image: QImage, boxes: list, fps: float) -> None:
        self.block._show_frame(image, boxes, fps)

    @Slot(dict)
    def on_status(self, st: dict) -> None:
        self.block._show_status(st)


class CameraBlock(Block):
    key = "camera"
    title = "Camera, YOLO"
    status = "live"
    live_slot = "main"

    def __init__(self, make_detector: Callable[[], Any] | None = None) -> None:
        """``make_detector`` overrides the YOLO detector (tests pass a fake)."""
        super().__init__()
        self._make_detector = make_detector
        self._stopped = False
        self.view: CameraView | None = None
        self.worker: Any = None
        self.cam_status: dict[str, Any] = {"state": "starting"}
        self.person_ahead = False
        self.source_spec = settings.CAMERA_SOURCE
        self.conf = settings.YOLO_CONF
        self.yolo_on = True
        self.show_boxes = True
        self._receiver: _UiReceiver | None = None
        self._status_label: QLabel | None = None
        self._source_label: QLabel | None = None
        self._conf_label: QLabel | None = None

    # --- lifecycle ---------------------------------------------------------------------
    def start(self, ctx: BlockContext) -> None:
        super().start(ctx)
        from sentinel_command.blocks.camera.worker import CameraWorker

        q = QSettings()
        self.source_spec = str(q.value("camera/source", settings.CAMERA_SOURCE))
        self.yolo_on = _as_bool(q.value("camera/yolo"), True)
        self.show_boxes = _as_bool(q.value("camera/show_boxes"), True)
        try:
            self.conf = float(q.value("camera/conf", settings.YOLO_CONF))
        except (TypeError, ValueError):
            self.conf = settings.YOLO_CONF
        self._receiver = _UiReceiver(self)
        self.worker = CameraWorker(self._log, self._make_detector)
        self.worker.frame_ready.connect(self._receiver.on_frame, Qt.ConnectionType.QueuedConnection)
        self.worker.status.connect(self._receiver.on_status, Qt.ConnectionType.QueuedConnection)
        self.worker.set_yolo(self.yolo_on)
        self.worker.set_conf(self.conf)
        self.worker.start(self.source_spec)

    def stop(self) -> None:
        self._stopped = True                  # signals already queued must not reach the widgets
        if self.worker is not None:
            self.worker.stop()

    def _view_alive(self) -> bool:
        """False once stopped or once Qt deleted the view (window closed)."""
        if getattr(self, "_stopped", False) or self.view is None:
            return False
        import shiboken6

        return shiboken6.isValid(self.view)

    def set_source(self, spec: str) -> None:
        """Settings page "Apply": save and switch source without restarting the app."""
        spec = spec.strip()
        QSettings().setValue("camera/source", spec)
        self.source_spec = spec
        self._log("info", f"camera source set to {spec}")
        if self._source_label is not None:
            self._source_label.setText(f"Source: {spec}")
        if self.view is not None:
            self.view.clear()
        self.cam_status = {"state": "starting", "source": spec}
        if self.worker is not None:
            self.worker.start(spec)

    def _log(self, level: str, text: str) -> None:
        if self.ctx is not None:
            self.ctx.events.add(level, "camera", text)   # EventLog is thread-safe

    # --- widgets -------------------------------------------------------------------------
    def live_panel(self, parent: QWidget) -> QWidget:
        self.view = CameraView(parent)
        self.view.show_boxes = self.show_boxes
        return self.view

    def controls(self, parent: QWidget) -> QWidget:
        w = QWidget(parent)
        lay = QVBoxLayout(w)
        lay.setContentsMargins(4, 2, 4, 2)
        row = QHBoxLayout()
        self.yolo_box = QCheckBox("YOLO detection", w)
        self.yolo_box.setChecked(self.yolo_on)
        self.yolo_box.toggled.connect(self._set_yolo)
        boxes = QCheckBox("Show boxes", w)
        boxes.setChecked(self.show_boxes)
        boxes.toggled.connect(self._set_show_boxes)
        row.addWidget(self.yolo_box)
        row.addWidget(boxes)
        row.addStretch(1)
        lay.addLayout(row)
        crow = QHBoxLayout()
        self._conf_label = QLabel(w)
        slider = QSlider(Qt.Orientation.Horizontal, w)
        slider.setRange(int(settings.YOLO_CONF_MIN * 100), int(settings.YOLO_CONF_MAX * 100))
        slider.setValue(int(round(self.conf * 100)))
        slider.valueChanged.connect(lambda v: self._set_conf(v / 100))
        crow.addWidget(QLabel("Confidence", w))
        crow.addWidget(slider, 1)
        crow.addWidget(self._conf_label)
        lay.addLayout(crow)
        self._source_label = QLabel(f"Source: {self.source_spec}", w)
        self._status_label = QLabel("starting...", w)
        self._status_label.setObjectName("mono")
        for lab in (self._source_label, self._status_label):
            lab.setWordWrap(True)
        lay.addWidget(self._source_label)
        lay.addWidget(self._status_label)
        for c in (self.yolo_box, boxes, slider):
            c.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self._set_conf(self.conf, save=False)
        return w

    def _set_yolo(self, on: bool) -> None:
        self.yolo_on = on
        QSettings().setValue("camera/yolo", on)
        self._log("info", f"YOLO {'on' if on else 'off'}")
        if not on:
            self.person_ahead = False
        if self.worker is not None:
            self.worker.set_yolo(on)

    def _set_show_boxes(self, on: bool) -> None:
        self.show_boxes = on
        QSettings().setValue("camera/show_boxes", on)
        if self.view is not None:
            self.view.show_boxes = on
            self.view.update()

    def _set_conf(self, conf: float, save: bool = True) -> None:
        self.conf = conf
        if self._conf_label is not None:
            self._conf_label.setText(f"{conf:.2f}")
        if save:
            QSettings().setValue("camera/conf", conf)
        if self.worker is not None:
            self.worker.set_conf(conf)

    # --- UI-thread slots (via _UiReceiver) -------------------------------------------------
    def _show_frame(self, image: QImage, boxes: list, fps: float) -> None:
        if getattr(self, "_stopped", False):
            return                          # delivered after stop(): drop it
        try:
            if self.cam_status.get("state") == "lost":
                return                      # a frame from before the loss: keep the view clear
            if self._view_alive():
                self.view.set_frame(image, fps)
                self.view.set_detections(boxes)
            self.person_ahead = self._person_ahead(boxes, image.width(), image.height())
        finally:
            if self.worker is not None:
                self.worker.consumed()

    def _person_ahead(self, boxes: list[tuple[QRectF, str, float]], w: int, h: int) -> bool:
        if not self.yolo_on or w <= 0 or h <= 0:
            return False
        return any(label == "person" and conf >= self.conf
                   and r.width() * r.height() / (w * h) >= settings.PERSON_AHEAD_AREA
                   for r, label, conf in boxes)

    def _show_status(self, st: dict[str, Any]) -> None:
        if getattr(self, "_stopped", False):
            return
        self.cam_status = st
        if st.get("state") == "lost":
            self.person_ahead = False
            if self._view_alive():
                self.view.clear()
        if self._status_label is not None and shiboken_valid(self._status_label):
            text = status_line(st)
            if st.get("state") == "lost":
                text = f"Camera lost: {st.get('error') or 'no frames'}"
            self._status_label.setText(text)

    # --- alerts (advisory only) -------------------------------------------------------------
    def alerts(self, state: VehicleState) -> list[Alert]:
        st = self.cam_status
        out: list[Alert] = []
        if st.get("state") == "lost":
            out.append(Alert("Camera lost", "alert"))
        if self.yolo_on and st.get("yolo_error"):
            reason = str(st["yolo_error"]).split(":")[0]
            out.append(Alert(f"YOLO off: {reason}", "warn"))
        if self.yolo_on and st.get("on_cpu"):
            out.append(Alert("YOLO on CPU", "warn"))
        if self.person_ahead and st.get("state") != "lost":
            out.append(Alert("Person ahead", "warn"))
        return out
