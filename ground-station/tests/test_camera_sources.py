"""Frame sources, with the ESP32-CAM source tested against the fake ESP32-CAM."""

from __future__ import annotations

import time

import numpy as np
import pytest

from sentinel_command.blocks.camera.sources import (Esp32CamSource, FileSource, PatternSource,
                                                    SourceError, WebcamSource, make_source)

cv2 = pytest.importorskip("cv2")

from sentinel_command.sim.fake_camera import FakeCamera  # noqa: E402


@pytest.fixture
def cam():
    c = FakeCamera("pattern", port=0).start()
    yield c
    c.stop()


def test_make_source_parses_specs() -> None:
    assert isinstance(make_source("webcam:0"), WebcamSource)
    s = make_source("esp32cam:192.168.137.50")
    assert isinstance(s, Esp32CamSource) and s.url == "http://192.168.137.50:81/stream"
    assert make_source("esp32cam:10.0.0.2:8081").port == 8081
    assert isinstance(make_source("file:demo.mp4"), FileSource)
    assert isinstance(make_source("pattern"), PatternSource)
    for bad in ("esp32cam:", "file:", "webcam:x", "rtsp://x"):
        with pytest.raises(SourceError):
            make_source(bad)


def test_pattern_source() -> None:
    s = PatternSource(fps=100)
    s.open()
    a, b = s.read(), s.read()
    assert a.shape == (480, 640, 3) and a.dtype == np.uint8
    assert not np.array_equal(a, b)
    s.close()


def test_esp32cam_frames_arrive(cam: FakeCamera) -> None:
    logs: list[tuple[str, str]] = []
    src = Esp32CamSource("127.0.0.1", cam.port, control_port=cam.port, log=lambda l, t: logs.append((l, t)))
    src.open()
    try:
        frames = [src.read() for _ in range(5)]
    finally:
        src.close()
    assert all(f is not None and f.shape == (480, 640, 3) for f in frames)
    assert ("framesize", "8") in cam.control_log and ("quality", "12") in cam.control_log


def test_esp32cam_control_failure_is_not_fatal(cam: FakeCamera) -> None:
    logs: list[tuple[str, str]] = []
    src = Esp32CamSource("127.0.0.1", cam.port, control_port=1, log=lambda l, t: logs.append((l, t)))
    src.open()
    assert src.read() is not None
    src.close()
    assert any(level == "warn" and "control" in text for level, text in logs)


def test_esp32cam_unreachable_raises() -> None:
    src = Esp32CamSource("127.0.0.1", 1, configure=False, connect_timeout_s=1.0)
    with pytest.raises(SourceError, match="cannot reach"):
        src.open()


def test_esp32cam_drop_and_reconnect() -> None:
    cam = FakeCamera("pattern", port=0, drop_after=0.5).start()
    try:
        src = Esp32CamSource("127.0.0.1", cam.port, configure=False, timeout_s=1.0)
        src.open()
        assert src.read() is not None
        t0 = time.monotonic()
        dropped = False
        while time.monotonic() - t0 < 3:
            try:
                if src.read() is None:
                    dropped = True
                    break
            except SourceError:
                dropped = True
                break
        assert dropped, "drop not detected"
        src.open()                                   # reconnect
        assert src.read() is not None
        assert cam.connections == 2
        src.close()
    finally:
        cam.stop()


def test_esp32cam_detects_server_gone(cam: FakeCamera) -> None:
    src = Esp32CamSource("127.0.0.1", cam.port, configure=False, timeout_s=1.0)
    src.open()
    assert src.read() is not None
    cam.stop()
    t0 = time.monotonic()
    with pytest.raises(SourceError):
        for _ in range(100):
            if src.read() is None:
                raise SourceError("timeout")
    assert time.monotonic() - t0 < 1.6
    src.close()


def test_esp32cam_keeps_only_newest_jpeg() -> None:
    src = Esp32CamSource("x", configure=False)
    jpgs = [cv2.imencode(".jpg", np.full((8, 8, 3), v, np.uint8))[1].tobytes() for v in (10, 200)]
    src._buf += b"--b\r\n" + jpgs[0] + b"\r\n--b\r\n" + jpgs[1] + b"\r\n--b\r\n" + jpgs[0][:20]
    newest = src._take_newest_jpeg()
    assert newest == jpgs[1]
    assert bytes(src._buf) == b"\r\n--b\r\n" + jpgs[0][:20]     # partial next frame kept


def test_file_source_loops(tmp_path) -> None:
    path = str(tmp_path / "clip.avi")
    w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 50, (640, 480))
    for i in range(3):
        w.write(np.full((480, 640, 3), i * 60, np.uint8))
    w.release()
    src = FileSource(path)
    src.open()
    frames = [src.read() for _ in range(7)]       # more than the file has: it loops
    src.close()
    assert all(f is not None and f.shape == (480, 640, 3) for f in frames)


def test_file_source_missing() -> None:
    with pytest.raises(SourceError):
        FileSource("does/not/exist.mp4").open()
