"""Frame sources for the camera block. No Qt in here.

Every source implements ``FrameSource``: ``open()`` (raises ``SourceError``
with a readable message), ``read()`` (a BGR ``np.ndarray`` or ``None`` when no
frame arrived within ``CAMERA_TIMEOUT_S``) and ``close()`` (idempotent).

Pick one with ``make_source(spec)``:
  "webcam:0"        laptop webcam (DirectShow on Windows)
  "esp32cam:<ip>"   ESP32-CAM MJPEG at http://<ip>:81/stream  ("esp32cam:<ip>:<port>" also works)
  "file:<path>"     video file, looped at its own fps
  "pattern"         moving test image with a frame counter (no camera, no OpenCV needed)

Extension point: a new camera type (RTSP, USB3 vision...) is a new class with
these three methods plus one branch in ``make_source``.
"""

from __future__ import annotations

import http.client
import socket
import sys
import threading
import time
import urllib.request
from collections.abc import Callable
from typing import Any, Protocol

import numpy as np

from sentinel_command import settings

Log = Callable[[str, str], None]          # (level, text) -> None; level "info" | "warn" | "alert"
SOI, EOI = b"\xff\xd8", b"\xff\xd9"
MAX_BUFFER = 4 * 1024 * 1024              # drop garbage if no JPEG end marker within 4 MB


class SourceError(RuntimeError):
    """A source could not be opened or broke; the message is shown to the operator."""


class FrameSource(Protocol):
    name: str

    def open(self) -> None: ...
    def read(self) -> np.ndarray | None: ...
    def close(self) -> None: ...


def _nolog(_level: str, _text: str) -> None:
    pass


def cv2_module() -> Any:
    """Import OpenCV lazily so the app runs without the ``vision`` extra."""
    try:
        import cv2
    except ImportError as e:
        raise SourceError("OpenCV not installed: pip install -e .[vision]") from e
    return cv2


# --- webcam ---------------------------------------------------------------------------

class WebcamSource:
    def __init__(self, index: int = 0, width: int = settings.CAMERA_WIDTH,
                 height: int = settings.CAMERA_HEIGHT) -> None:
        self.index, self.width, self.height = index, width, height
        self.name = f"webcam:{index}"
        self._cap: Any = None

    def open(self) -> None:
        cv2 = cv2_module()
        backend = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
        cap = cv2.VideoCapture(self.index, backend)
        if not cap.isOpened():
            cap.release()
            raise SourceError(f"webcam {self.index} not found or busy")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._cap = cap

    def read(self) -> np.ndarray | None:
        if self._cap is None:
            raise SourceError("not open")
        ok, frame = self._cap.read()
        return frame if ok else None

    def close(self) -> None:
        cap, self._cap = self._cap, None
        if cap is not None:
            cap.release()


# --- video file -------------------------------------------------------------------------

class FileSource:
    def __init__(self, path: str) -> None:
        self.path = path
        self.name = f"file:{path}"
        self._cap: Any = None
        self._period = 1 / 25
        self._next = 0.0

    def open(self) -> None:
        cv2 = cv2_module()
        cap = cv2.VideoCapture(self.path)
        if not cap.isOpened():
            cap.release()
            raise SourceError(f"cannot open video file {self.path}")
        fps = cap.get(cv2.CAP_PROP_FPS)
        self._period = 1 / fps if fps and 1 <= fps <= 240 else 1 / 25
        self._cap, self._next = cap, time.monotonic()

    def read(self) -> np.ndarray | None:
        if self._cap is None:
            raise SourceError("not open")
        delay = self._next - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self._next = max(self._next + self._period, time.monotonic() - self._period)
        ok, frame = self._cap.read()
        if not ok:                                    # end of file: loop
            self._cap.set(cv2_module().CAP_PROP_POS_FRAMES, 0)
            ok, frame = self._cap.read()
        return frame if ok else None

    def close(self) -> None:
        cap, self._cap = self._cap, None
        if cap is not None:
            cap.release()


# --- test pattern ---------------------------------------------------------------------------

class PatternSource:
    """A moving gradient with a bouncing square and a frame counter."""

    def __init__(self, fps: float = 25.0, width: int = settings.CAMERA_WIDTH,
                 height: int = settings.CAMERA_HEIGHT) -> None:
        self.name = "pattern"
        self.width, self.height, self.period = width, height, 1 / fps
        self.count = 0
        self._open = False
        self._next = 0.0
        x = np.linspace(0, 255, width, dtype=np.float32)
        y = np.linspace(0, 255, height, dtype=np.float32)
        self._base = np.dstack([np.tile(x, (height, 1)), np.tile(y[:, None], (1, width)),
                                np.full((height, width), 96, np.float32)]).astype(np.uint8)

    def open(self) -> None:
        self._open, self._next = True, time.monotonic()

    def read(self) -> np.ndarray | None:
        if not self._open:
            raise SourceError("not open")
        delay = self._next - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self._next = max(self._next + self.period, time.monotonic() - self.period)
        self.count += 1
        frame = np.roll(self._base, self.count * 4, axis=1).copy()
        s = 80
        span = self.width - s
        x = abs((self.count * 6) % (2 * span) - span)
        y = (self.height - s) // 2
        frame[y:y + s, x:x + s] = (255, 255, 255)
        try:
            import cv2
            cv2.putText(frame, f"frame {self.count}", (12, self.height - 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
        except ImportError:
            pass
        return frame

    def close(self) -> None:
        self._open = False


# --- ESP32-CAM ----------------------------------------------------------------------------

class Esp32CamSource:
    """MJPEG over HTTP from the ESP32-CAM (esp32-camera CameraWebServer format).

    The response is read as raw bytes and each JPEG is cut out between the
    FF D8 / FF D9 markers here, so nothing buffers frames behind our back.
    If several complete JPEGs are waiting, only the newest is decoded.
    """

    def __init__(self, host: str, port: int = settings.ESP32CAM_STREAM_PORT,
                 control_port: int = settings.ESP32CAM_CONTROL_PORT,
                 timeout_s: float = settings.CAMERA_TIMEOUT_S,
                 connect_timeout_s: float = settings.CAMERA_CONNECT_TIMEOUT_S,
                 configure: bool = True, log: Log = _nolog) -> None:
        self.host, self.port, self.control_port = host, port, control_port
        self.timeout_s, self.connect_timeout_s = timeout_s, connect_timeout_s
        self.configure = configure
        self.log = log
        self.name = f"esp32cam:{host}" + ("" if port == settings.ESP32CAM_STREAM_PORT else f":{port}")
        self.url = f"http://{host}:{port}/stream"
        self._conn: http.client.HTTPConnection | None = None
        self._resp: http.client.HTTPResponse | None = None
        self._sock: socket.socket | None = None
        self._buf = bytearray()
        self._lock = threading.Lock()
        self._configured = False

    def open(self) -> None:
        self.close()
        if self.configure and not self._configured:
            self._configured = True       # once per source; a failure is only logged
            self._set_control("framesize", settings.ESP32CAM_FRAMESIZE_VGA)
            self._set_control("quality", settings.ESP32CAM_JPEG_QUALITY)
        conn = http.client.HTTPConnection(self.host, self.port, timeout=self.connect_timeout_s)
        try:
            conn.request("GET", "/stream")
            resp = conn.getresponse()
        except (OSError, http.client.HTTPException) as e:
            conn.close()
            raise SourceError(f"cannot reach {self.url}: {e}") from e
        ctype = resp.getheader("Content-Type", "")
        if resp.status != 200 or "multipart" not in ctype:
            conn.close()
            raise SourceError(f"{self.url}: HTTP {resp.status} {ctype!r} (not an MJPEG stream)")
        sock = conn.sock
        if sock is not None:
            sock.settimeout(self.timeout_s)
        with self._lock:
            self._conn, self._resp, self._sock = conn, resp, sock
            self._buf.clear()

    def _set_control(self, var: str, val: int) -> None:
        url = f"http://{self.host}:{self.control_port}/control?var={var}&val={val}"
        try:
            with urllib.request.urlopen(url, timeout=1.0) as r:
                r.read()
            self.log("info", f"ESP32-CAM {var}={val} set")
        except OSError as e:
            self.log("warn", f"ESP32-CAM control {var}={val} failed ({e}); using the board's setting")

    def read(self) -> np.ndarray | None:
        """Newest complete JPEG, or None if none completed within ``timeout_s``."""
        resp = self._resp
        if resp is None:
            raise SourceError("not open")
        deadline = time.monotonic() + self.timeout_s
        while True:
            jpg = self._take_newest_jpeg()
            if jpg is not None:
                frame = cv2_module().imdecode(np.frombuffer(jpg, np.uint8), 1)
                if frame is not None:
                    return frame
                continue                                  # corrupt JPEG: try the next one
            if time.monotonic() > deadline:
                return None
            try:
                chunk = resp.read1(65536)
            except (TimeoutError, socket.timeout):
                return None
            except (OSError, ValueError, AttributeError, http.client.HTTPException) as e:
                raise SourceError(f"stream broke: {e}") from e
            if not chunk:
                raise SourceError("stream closed by the camera")
            self._buf += chunk
            if len(self._buf) > MAX_BUFFER:
                del self._buf[:-65536]

    def _take_newest_jpeg(self) -> bytes | None:
        buf = self._buf
        end = buf.rfind(EOI)
        if end < 0:
            return None
        start = buf.rfind(SOI, 0, end)
        if start < 0:
            del buf[: end + 2]
            return None
        jpg = bytes(buf[start : end + 2])
        del buf[: end + 2]
        return jpg

    def close(self) -> None:
        """Safe to call from another thread: unblocks a pending read()."""
        with self._lock:
            conn, sock = self._conn, self._sock
            self._conn = self._resp = self._sock = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if conn is not None:
            conn.close()


# --- factory --------------------------------------------------------------------------------

def make_source(spec: str, log: Log = _nolog) -> FrameSource:
    """Build a source from a ``CAMERA_SOURCE`` string."""
    spec = spec.strip()
    kind, _, arg = spec.partition(":")
    kind = kind.lower()
    if kind == "webcam":
        try:
            return WebcamSource(int(arg or 0))
        except ValueError as e:
            raise SourceError(f"bad webcam index in {spec!r}") from e
    if kind == "esp32cam":
        if not arg:
            raise SourceError("esp32cam needs an IP, e.g. esp32cam:192.168.137.50")
        host, _, port = arg.partition(":")
        return Esp32CamSource(host, int(port) if port else settings.ESP32CAM_STREAM_PORT, log=log)
    if kind == "file":
        if not arg:
            raise SourceError("file needs a path, e.g. file:demo.mp4")
        return FileSource(arg)
    if kind == "pattern":
        return PatternSource()
    raise SourceError(f"unknown camera source {spec!r} (use webcam:0, esp32cam:<ip>, file:<path> or pattern)")
