"""Camera pipeline: reader thread + detector thread, newest-frame handoff. No Qt.

 reader    source.read() in a loop -> keeps only the newest (frame_id, t, frame).
           None / error -> state "lost", close, retry open() with back-off.
 detector  takes the newest frame it has not processed; with YOLO on runs
           detect(), with YOLO off (or unavailable) passes it through; then
           publishes Result(frame_id, frame, detections, infer_ms).

No queues anywhere: a slow stage simply skips to the newest frame, so a frame
is always shown together with its own detections, never with older boxes.

Callbacks run on the pipeline threads: ``on_result`` per result,
``on_status`` about once per ``status_period_s``. ``stop()`` returns within ~1 s.
"""

from __future__ import annotations

import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import asdict, dataclass
from typing import Any

import numpy as np

from sentinel_command import settings
from sentinel_command.blocks.camera.detector import Detection, DetectorUnavailable
from sentinel_command.blocks.camera.sources import FrameSource, SourceError

Log = Callable[[str, str], None]


@dataclass
class Result:
    frame_id: int
    t: float
    frame: np.ndarray
    detections: list[Detection]
    infer_ms: float | None        # None when YOLO did not run on this frame


@dataclass
class Status:
    state: str = "starting"       # "starting" | "live" | "lost" | "no_yolo"
    source: str = ""
    cam_fps: float = 0.0
    yolo_fps: float = 0.0
    display_fps: float = 0.0
    infer_ms: float = 0.0
    yolo_enabled: bool = True
    yolo_ready: bool = False
    yolo_loading: bool = False
    yolo_error: str = ""
    model: str = ""               # e.g. "yolo26x (TensorRT)"
    on_cpu: bool = False
    error: str = ""               # last camera error text
    frame_size: tuple[int, int] = (0, 0)

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


class _Rate:
    """Events per second over a sliding window."""

    def __init__(self, window_s: float) -> None:
        self.window = window_s
        self.times: deque[float] = deque()

    def tick(self, now: float) -> None:
        self.times.append(now)
        self.prune(now)

    def prune(self, now: float) -> None:
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()

    def rate(self, now: float) -> float:
        self.prune(now)
        return len(self.times) / self.window


def _nolog(_level: str, _text: str) -> None:
    pass


class Pipeline:
    def __init__(self, source: FrameSource, detector: Any | None, *,
                 on_result: Callable[[Result], None], on_status: Callable[[Status], None],
                 yolo_enabled: bool = True, log: Log = _nolog,
                 backoff_s: tuple[float, ...] = settings.CAMERA_BACKOFF_S,
                 status_period_s: float = settings.CAMERA_STATUS_PERIOD_S) -> None:
        """``detector`` needs ``load()``, ``detect(frame)``, ``description`` and
        ``on_cpu`` (see ``Detector``); None means video only."""
        self.source = source
        self.detector = detector
        self.on_result, self.on_status = on_result, on_status
        self.log = log
        self.backoff = backoff_s
        self.period = status_period_s
        self.yolo_enabled = yolo_enabled
        self._cond = threading.Condition()
        self._newest: tuple[int, float, np.ndarray] | None = None
        self._next_id = 1
        self._stop = threading.Event()
        self._status = Status(source=source.name, yolo_enabled=yolo_enabled)
        self._cam_rate = _Rate(status_period_s)
        self._yolo_rate = _Rate(status_period_s)
        self._out_rate = _Rate(status_period_s)
        self._infer_ms: deque[float] = deque(maxlen=30)
        self._threads: list[threading.Thread] = []
        self._ever_live = False
        self._status_dirty = False

    # --- control -----------------------------------------------------------------------
    def start(self) -> None:
        self._threads = [threading.Thread(target=self._reader, name="cam-reader", daemon=True),
                         threading.Thread(target=self._detector, name="cam-detector", daemon=True)]
        for t in self._threads:
            t.start()

    def stop(self, timeout_s: float = 1.0) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        deadline = time.monotonic() + timeout_s
        reader = self._threads[0] if self._threads else None
        if reader is not None:
            reader.join(timeout=max(0.0, timeout_s / 2))
            if reader.is_alive():                     # blocked in read(): unblock it
                self.source.close()
        for t in self._threads:
            t.join(timeout=max(0.0, deadline - time.monotonic()))
        self.source.close()

    def set_yolo(self, enabled: bool) -> None:
        self.yolo_enabled = enabled

    @property
    def status(self) -> Status:
        return self._status

    # --- reader ------------------------------------------------------------------------
    def _set_state(self, state: str, error: str = "") -> None:
        st = self._status
        if state == st.state and error == st.error:
            return
        prev = st.state
        st.state, st.error = state, error
        if state != prev:
            self._status_dirty = True              # publish at once, not at the next period
            with self._cond:
                self._cond.notify_all()
        if state == "lost" and prev != "lost":
            self.log("alert", f"camera lost: {self.source.name}" + (f" ({error})" if error else ""))
        elif state == "live" and prev in ("lost", "starting"):
            if self._ever_live:
                self.log("info", f"camera reconnected: {self.source.name}")
            else:
                self.log("info", f"camera opened: {self.source.name}")
            self._ever_live = True

    def _reader(self) -> None:
        attempt = 0
        is_open = False
        while not self._stop.is_set():
            if not is_open:
                try:
                    self.source.open()
                    is_open = True
                except (SourceError, OSError) as e:
                    self._set_state("lost", str(e))
                    self._stop.wait(self.backoff[min(attempt, len(self.backoff) - 1)])
                    attempt += 1
                    continue
            try:
                frame = self.source.read()
                err = "" if frame is not None else f"no frame for {settings.CAMERA_TIMEOUT_S:.1f} s"
            except (SourceError, OSError) as e:
                frame, err = None, str(e)
            if self._stop.is_set():
                break
            if frame is None:
                self._set_state("lost", err)
                self.source.close()
                is_open = False
                self._stop.wait(self.backoff[min(attempt, len(self.backoff) - 1)])
                attempt += 1
                continue
            attempt = 0
            now = time.monotonic()
            with self._cond:
                self._newest = (self._next_id, now, frame)
                self._next_id += 1
                self._cond.notify_all()
            self._cam_rate.tick(now)
            self._status.frame_size = (frame.shape[1], frame.shape[0])
            if self._status.state in ("starting", "lost"):
                self._set_state("live")
        self.source.close()

    # --- detector ------------------------------------------------------------------------
    def _load_detector(self) -> None:
        st = self._status
        if self.detector is None:
            st.yolo_error = "no detector"
            return
        st.yolo_loading = True
        try:
            self.detector.load()
            st.yolo_ready = True
            st.model = self.detector.description
            st.on_cpu = bool(getattr(self.detector, "on_cpu", False))
        except DetectorUnavailable as e:
            st.yolo_error = str(e)
            self.log("warn", f"YOLO off: {e}")
        except Exception as e:  # noqa: BLE001 - never let the model kill the video
            st.yolo_error = f"load failed: {e!r}"
            self.log("alert", f"YOLO off: load failed: {e!r}")
        finally:
            st.yolo_loading = False
            self._status_dirty = True

    def _detector(self) -> None:
        last_id = 0
        last_status = 0.0
        loader: threading.Thread | None = None
        failed_once = False
        while not self._stop.is_set():
            # load the model in the background the first time YOLO is wanted;
            # frames pass through meanwhile
            if self.yolo_enabled and loader is None and self.detector is not None:
                loader = threading.Thread(target=self._load_detector, name="cam-yolo-load", daemon=True)
                loader.start()
            elif self.detector is None and not self._status.yolo_error:
                self._status.yolo_error = "no detector"
            with self._cond:
                self._cond.wait_for(lambda: self._stop.is_set() or self._status_dirty or
                                    (self._newest is not None and self._newest[0] > last_id), timeout=0.1)
                item = self._newest if self._newest is not None and self._newest[0] > last_id else None
            now = time.monotonic()
            if item is not None and not self._stop.is_set():
                frame_id, t, frame = item
                last_id = frame_id
                dets: list[Detection] = []
                infer_ms: float | None = None
                if self.yolo_enabled and self._status.yolo_ready:
                    t0 = time.perf_counter()
                    try:
                        dets = self.detector.detect(frame)
                        infer_ms = (time.perf_counter() - t0) * 1000
                        self._infer_ms.append(infer_ms)
                        self._yolo_rate.tick(time.monotonic())
                        failed_once = False
                    except Exception as e:  # noqa: BLE001
                        if not failed_once:
                            self.log("alert", f"YOLO inference failed: {e!r}")
                            failed_once = True
                self.on_result(Result(frame_id, t, frame, dets, infer_ms))
                self._out_rate.tick(time.monotonic())
            if self._status_dirty or now - last_status >= self.period:
                self._status_dirty = False
                last_status = now
                self._publish_status(now)

    def _publish_status(self, now: float) -> None:
        st = self._status
        st.cam_fps = self._cam_rate.rate(now)
        st.yolo_fps = self._yolo_rate.rate(now)
        st.display_fps = self._out_rate.rate(now)
        st.infer_ms = float(np.median(self._infer_ms)) if self._infer_ms else 0.0
        st.yolo_enabled = self.yolo_enabled
        snap = Status(**asdict(st))
        if snap.state == "live" and self.yolo_enabled and not snap.yolo_ready and not snap.yolo_loading \
                and snap.yolo_error:
            snap.state = "no_yolo"
        self.on_status(snap)


__all__ = ["Pipeline", "Result", "Status"]
