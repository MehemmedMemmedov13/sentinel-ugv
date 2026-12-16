"""Qt bridge: pipeline results (worker threads) -> Qt signals (UI thread).

The pipeline calls ``_on_result`` / ``_on_status`` on its own threads; this
object converts the frame to a QImage there (QImage is safe off the GUI
thread, QPixmap is not) and emits signals. Receivers must be QObjects living
on the UI thread (queued connections); nothing here touches a widget.

No queue between threads and UI either: at most one ``frame_ready`` is in
flight. Newer frames replace the waiting one until the UI calls
``consumed()``; then the newest is emitted.
"""

from __future__ import annotations

import threading
from collections.abc import Callable
from typing import Any

import numpy as np
from PySide6.QtCore import QObject, QRectF, Signal
from PySide6.QtGui import QImage

from sentinel_command.blocks.camera.detector import Detection, Detector
from sentinel_command.blocks.camera.pipeline import Pipeline, Result, Status
from sentinel_command.blocks.camera.sources import FrameSource, SourceError, make_source

Log = Callable[[str, str], None]
BoxList = list[tuple[QRectF, str, float]]


def bgr_to_qimage(frame: np.ndarray) -> QImage:
    """BGR (OpenCV) -> RGB QImage that owns its pixels (``.copy()``)."""
    rgb = np.ascontiguousarray(frame[:, :, ::-1])
    h, w = rgb.shape[:2]
    return QImage(rgb.data, w, h, 3 * w, QImage.Format.Format_RGB888).copy()


def to_boxes(dets: list[Detection]) -> BoxList:
    return [(QRectF(d.x1, d.y1, d.width, d.height), d.label, d.conf) for d in dets]


class CameraWorker(QObject):
    frame_ready = Signal(QImage, list, float)     # image, [(QRectF, label, conf)], display fps
    status = Signal(dict)                         # Status.as_dict()

    def __init__(self, log: Log, make_detector: Callable[[], Any] | None = None,
                 parent: QObject | None = None) -> None:
        """``make_detector`` builds a fresh detector per source (tests inject fakes)."""
        super().__init__(parent)
        self.log = log
        self.make_detector = make_detector or (lambda: Detector(log=log))
        self.pipeline: Pipeline | None = None
        self.detector: Any = None
        self._fps = 0.0
        self.yolo_enabled = True
        self.conf: float | None = None
        self._lock = threading.Lock()
        self._waiting: tuple[QImage, BoxList, float] | None = None
        self._in_flight = False

    def start(self, spec: str | FrameSource) -> None:
        """Start (or restart) on a source spec such as "webcam:0" or a FrameSource."""
        self.stop()
        try:
            source = make_source(spec, log=self.log) if isinstance(spec, str) else spec
        except SourceError as e:
            self.log("alert", f"camera source error: {e}")
            self.status.emit(Status(state="lost", source=str(spec), error=str(e),
                                    yolo_enabled=self.yolo_enabled).as_dict())
            return
        if self.detector is None:                 # keep a loaded model across source changes
            self.detector = self.make_detector()
            if self.conf is not None and self.detector is not None:
                self.detector.conf = self.conf
        self.pipeline = Pipeline(source, self.detector, on_result=self._on_result,
                                 on_status=self._on_status, yolo_enabled=self.yolo_enabled, log=self.log)
        self.pipeline.start()

    def stop(self) -> None:
        if self.pipeline is not None:
            self.pipeline.stop()
            self.pipeline = None
        with self._lock:
            self._waiting, self._in_flight = None, False

    def set_yolo(self, enabled: bool) -> None:
        self.yolo_enabled = enabled
        if self.pipeline is not None:
            self.pipeline.set_yolo(enabled)

    def set_conf(self, conf: float) -> None:
        self.conf = conf
        if self.detector is not None:
            self.detector.conf = conf

    # --- pipeline threads --------------------------------------------------------------
    def _on_result(self, r: Result) -> None:
        payload = (bgr_to_qimage(r.frame), to_boxes(r.detections), self._fps)
        with self._lock:
            if self._in_flight:
                self._waiting = payload           # replace, never queue
                return
            self._in_flight = True
        self.frame_ready.emit(*payload)

    # --- UI thread ------------------------------------------------------------------------
    def consumed(self) -> None:
        """The UI drew the last frame: send the newest waiting one, if any."""
        with self._lock:
            payload, self._waiting = self._waiting, None
            self._in_flight = payload is not None
        if payload is not None:
            self.frame_ready.emit(*payload)

    def _on_status(self, s: Status) -> None:
        self._fps = s.display_fps
        if s.state == "lost":
            with self._lock:
                self._waiting = None          # never show a pre-loss frame after "lost"
        self.status.emit(s.as_dict())
