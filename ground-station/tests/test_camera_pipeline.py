"""Pipeline: newest frame wins, frames stay in sync with their boxes, reconnect, stop."""

from __future__ import annotations

import threading
import time

import numpy as np

from sentinel_command.blocks.camera.detector import Detection, DetectorUnavailable
from sentinel_command.blocks.camera.pipeline import Pipeline, Result, Status
from sentinel_command.blocks.camera.sources import SourceError


class CountingSource:
    """Each frame carries its own number in its pixels (frame n -> value n)."""

    name = "counting"

    def __init__(self, fps: float = 200.0, fail_after: int | None = None, fail_opens: int = 0) -> None:
        self.period = 1 / fps
        self.count = 0
        self.fail_after = fail_after
        self.fail_opens = fail_opens
        self.opens = 0
        self.is_open = False

    def open(self) -> None:
        self.opens += 1
        if self.opens > 1 and self.fail_opens > 0:
            self.fail_opens -= 1
            raise SourceError("camera unplugged")
        self.is_open = True

    def read(self):
        time.sleep(self.period)
        if self.fail_after is not None and self.count >= self.fail_after:
            self.fail_after = None
            return None                                   # one timeout -> "lost"
        self.count += 1
        f = np.zeros((48, 64, 3), np.uint8)
        f[0, 0, :] = [self.count % 256, (self.count >> 8) % 256, 0]
        return f

    def close(self) -> None:
        self.is_open = False


def frame_no(frame: np.ndarray) -> int:
    return int(frame[0, 0, 0]) + 256 * int(frame[0, 0, 1])


class SlowDetector:
    """Reports the frame number it saw as the label, so boxes can be matched to frames."""

    description = "slow (fake)"
    on_cpu = False

    def __init__(self, delay_s: float = 0.05, fail_load: bool = False) -> None:
        self.delay = delay_s
        self.fail_load = fail_load

    def load(self) -> None:
        if self.fail_load:
            raise DetectorUnavailable("ultralytics not installed")

    def detect(self, frame):
        time.sleep(self.delay)
        return [Detection(0, 0, 10, 10, 0, str(frame_no(frame)), 0.9)]


class Collector:
    def __init__(self) -> None:
        self.results: list[tuple[float, Result]] = []
        self.statuses: list[Status] = []
        self.logs: list[tuple[str, str]] = []

    def result(self, r: Result) -> None:
        self.results.append((time.monotonic(), r))

    def status(self, s: Status) -> None:
        self.statuses.append(s)

    def log(self, level: str, text: str) -> None:
        self.logs.append((level, text))


def run(source, detector, seconds: float, **kw) -> tuple[Collector, Pipeline]:
    c = Collector()
    p = Pipeline(source, detector, on_result=c.result, on_status=c.status, log=c.log,
                 status_period_s=0.2, backoff_s=(0.05, 0.1), **kw)
    p.start()
    time.sleep(seconds)
    p.stop()
    return c, p


def test_newest_frame_wins_and_boxes_match_their_frame() -> None:
    src = CountingSource(fps=200)
    c, _ = run(src, SlowDetector(0.05), 1.5)
    results = [r for _, r in c.results if r.infer_ms is not None]
    assert len(results) >= 10
    assert src.count > 2 * len(results)                     # slow detector skipped frames
    ids = [r.frame_id for r in results]
    assert ids == sorted(ids) and len(set(ids)) == len(ids)
    assert any(b - a > 1 for a, b in zip(ids, ids[1:]))     # gaps: dropped, not queued
    for r in results:
        assert r.frame_id == frame_no(r.frame)              # frame_id is the frame's own id
        assert r.detections[0].label == str(frame_no(r.frame))   # boxes from this very frame
    # no backlog: every result is about one detector-time old, never seconds
    lags = [t - r.t for t, r in c.results if r.infer_ms is not None]
    assert max(lags) < 0.2


def test_yolo_off_passes_frames_through_without_boxes() -> None:
    src = CountingSource(fps=100)
    c, _ = run(src, SlowDetector(0.05), 0.6, yolo_enabled=False)
    assert len(c.results) > 20
    assert all(r.detections == [] and r.infer_ms is None for _, r in c.results)


def test_detector_unavailable_video_continues() -> None:
    c, _ = run(CountingSource(fps=100), SlowDetector(fail_load=True), 0.8)
    assert len(c.results) > 20 and all(r.detections == [] for _, r in c.results)
    assert any(s.state == "no_yolo" and "ultralytics" in s.yolo_error for s in c.statuses)
    assert any("YOLO off" in t for _, t in c.logs)


def test_lost_reconnect_live() -> None:
    src = CountingSource(fps=100, fail_after=20, fail_opens=2)
    c, _ = run(src, None, 1.5)
    texts = [t for _, t in c.logs]
    assert any(t.startswith("camera opened") for t in texts)
    assert any(t.startswith("camera lost") for t in texts)
    assert any(t.startswith("camera reconnected") for t in texts)
    assert src.opens == 4                     # first, two failed retries, then success
    assert c.statuses[-1].state in ("live", "no_yolo")
    # frames after the reconnect still arrive
    assert c.results[-1][1].frame_id > 25


def test_status_reports_rates() -> None:
    c, _ = run(CountingSource(fps=100), SlowDetector(0.02), 1.2)
    s = c.statuses[-1]
    assert s.cam_fps > 50 and 10 < s.yolo_fps < 60 and s.infer_ms > 15
    assert s.model == "slow (fake)" and s.state == "live" and s.frame_size == (64, 48)


class BlockingSource:
    name = "blocking"

    def __init__(self) -> None:
        self.unblock = threading.Event()

    def open(self) -> None:
        self.unblock.clear()

    def read(self):
        self.unblock.wait(5)                  # like a hung socket; close() releases it
        raise SourceError("closed")

    def close(self) -> None:
        self.unblock.set()


def test_stop_returns_within_one_second() -> None:
    for src, det in ((BlockingSource(), SlowDetector(0.05)), (CountingSource(fps=30), SlowDetector(0.05))):
        p = Pipeline(src, det, on_result=lambda r: None, on_status=lambda s: None)
        p.start()
        time.sleep(0.3)
        t0 = time.monotonic()
        p.stop()
        assert time.monotonic() - t0 < 1.0
        assert not any(t.is_alive() for t in p._threads)
