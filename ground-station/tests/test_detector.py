"""Detector with a fake model object: no ultralytics, no GPU."""

from __future__ import annotations

import builtins
import json
from types import SimpleNamespace

import numpy as np
import pytest

from sentinel_command.blocks.camera import detector as det_mod
from sentinel_command.blocks.camera.detector import Detection, Detector, DetectorUnavailable, load_choice


class FakeBoxes:
    def __init__(self, rows: list[tuple[float, float, float, float, float, int]]) -> None:
        a = np.array(rows, dtype=np.float32).reshape(-1, 6)
        self.xyxy, self.conf, self.cls = a[:, :4], a[:, 4], a[:, 5]

    def __len__(self) -> int:
        return len(self.conf)


class FakeModel:
    names = {0: "person", 2: "car"}

    def __init__(self, rows) -> None:
        self.rows = rows
        self.calls: list[dict] = []

    def predict(self, frame, **kw):
        self.calls.append({"shape": frame.shape, **kw})
        return [SimpleNamespace(boxes=FakeBoxes(self.rows), names=self.names)]


FRAME = np.zeros((480, 640, 3), np.uint8)


def test_boxes_in_frame_pixels_and_labels() -> None:
    m = FakeModel([(100, 50, 300, 450, 0.91, 0), (600, 400, 700, 500, 0.7, 2)])
    d = Detector(model=m, conf=0.5)
    out = d.detect(FRAME)
    assert out[0] == Detection(100, 50, 300, 450, 0, "person", pytest.approx(0.91))
    assert out[1].label == "car"
    assert (out[1].x2, out[1].y2) == (640, 480)               # clipped to the frame
    assert m.calls[0]["imgsz"] == 640 and m.calls[0]["verbose"] is False
    assert m.calls[0]["shape"] == (480, 640, 3)


def test_conf_filtering_follows_threshold() -> None:
    m = FakeModel([(0, 0, 10, 10, 0.3, 0), (0, 0, 10, 10, 0.6, 0), (0, 0, 10, 10, 0.95, 2)])
    d = Detector(model=m, conf=0.5)
    assert [x.conf for x in d.detect(FRAME)] == [pytest.approx(0.6), pytest.approx(0.95)]
    d.conf = 0.9
    assert [x.label for x in d.detect(FRAME)] == ["car"]
    assert m.calls[-1]["conf"] == 0.9


def test_empty_result() -> None:
    assert Detector(model=FakeModel([])).detect(FRAME) == []


def test_area_fraction() -> None:
    d = Detection(0, 0, 320, 240, 0, "person", 0.9)
    assert d.area_fraction(640, 480) == pytest.approx(0.25)


def test_load_with_injected_model_warms_up() -> None:
    m = FakeModel([])
    logs: list[tuple[str, str]] = []
    d = Detector(model=m, log=lambda l, t: logs.append((l, t)))
    d.load()
    assert d.loaded and len(m.calls) == 1 and m.calls[0]["shape"] == (480, 640, 3)
    assert any("warm-up" in t for _, t in logs)


def test_unavailable_without_ultralytics(monkeypatch) -> None:
    real_import = builtins.__import__

    def no_ultralytics(name, *a, **kw):
        if name == "ultralytics" or name.startswith("ultralytics."):
            raise ImportError("No module named 'ultralytics'")
        return real_import(name, *a, **kw)

    monkeypatch.setattr(builtins, "__import__", no_ultralytics)
    with pytest.raises(DetectorUnavailable, match="ultralytics not installed"):
        Detector().load()


def test_detect_before_load_raises() -> None:
    with pytest.raises(DetectorUnavailable):
        Detector().detect(FRAME)


def test_load_choice(tmp_path) -> None:
    p = tmp_path / "choice.json"
    p.write_text(json.dumps({"model": "models/yolo26x.engine", "backend": "tensorrt",
                             "median_ms": 9.1, "p95_ms": 11.0, "date": "2026-11-28"}))
    c = load_choice(p)
    assert c and c.backend == "tensorrt" and c.p95_ms == 11.0
    assert c.path == det_mod.PROJECT_ROOT / "models" / "yolo26x.engine"
    assert load_choice(tmp_path / "missing.json") is None
    (tmp_path / "bad.json").write_text("{not json")
    assert load_choice(tmp_path / "bad.json") is None


def test_cpu_fallback_when_no_cuda(monkeypatch) -> None:
    monkeypatch.setattr(det_mod, "_cuda_available", lambda: False)
    logs: list[tuple[str, str]] = []
    d = Detector(log=lambda l, t: logs.append((l, t)))
    path, backend = d._pick_model()
    assert path.name == "yolo26s.pt" and backend == "cpu" and d.on_cpu and d.device == "cpu"
    assert any(level == "alert" and "CPU" in t for level, t in logs)


def test_choice_file_wins_when_cuda(monkeypatch, tmp_path) -> None:
    engine = tmp_path / "yolo26x.engine"
    engine.write_bytes(b"x")
    choice = tmp_path / "choice.json"
    choice.write_text(json.dumps({"model": str(engine), "backend": "tensorrt"}))
    monkeypatch.setattr(det_mod, "_cuda_available", lambda: True)
    d = Detector(choice_file=str(choice))
    assert d._pick_model() == (engine, "tensorrt")
