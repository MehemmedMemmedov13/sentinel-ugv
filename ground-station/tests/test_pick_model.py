"""tools/pick_model.py selection logic with fake timings (no GPU)."""

from __future__ import annotations

import json

import pytest

from sentinel_command.blocks.camera.detector import load_choice
from tools.pick_model import BenchResult, choose, percentile, table, write_choice

CANDS = ("yolo26x", "yolo26l", "yolo26m")


def r(name: str, p95: float, backend: str = "tensorrt", ok: bool = True) -> BenchResult:
    return BenchResult(name, f"models/{name}.{'engine' if backend == 'tensorrt' else 'pt'}",
                       backend, p95 * 0.8, p95, ok=ok)


def test_most_accurate_that_fits_wins() -> None:
    res = [r("yolo26x", 22.0), r("yolo26l", 15.0), r("yolo26m", 9.0)]
    assert choose(res, CANDS, 25).name == "yolo26x"


def test_falls_through_to_smaller_models() -> None:
    res = [r("yolo26x", 31.0), r("yolo26l", 24.9), r("yolo26m", 9.0)]
    assert choose(res, CANDS, 25).name == "yolo26l"
    assert choose(res, CANDS, 10).name == "yolo26m"


def test_tensorrt_preferred_and_pt_fallback() -> None:
    res = [r("yolo26x", 0, ok=False), r("yolo26x", 24.0, "pytorch"), r("yolo26l", 12.0)]
    pick = choose(res, CANDS, 25)
    assert (pick.name, pick.backend) == ("yolo26x", "pytorch")
    res2 = [r("yolo26x", 20.0, "pytorch"), r("yolo26x", 12.0)]
    assert choose(res2, CANDS, 25).backend == "tensorrt"


def test_nothing_fits_returns_fastest() -> None:
    res = [r("yolo26x", 60.0), r("yolo26l", 40.0), r("yolo26m", 30.0)]
    assert choose(res, CANDS, 25).name == "yolo26m"
    assert choose([r("yolo26x", 0, ok=False)], CANDS, 25) is None


def test_percentile() -> None:
    vals = list(range(1, 101))
    assert percentile(vals, 0.5) == pytest.approx(50.5)
    assert percentile(vals, 0.95) == pytest.approx(95.05)


def test_choice_file_round_trip(tmp_path) -> None:
    pick = r("yolo26x", 11.0)
    path = tmp_path / "models" / "choice.json"
    write_choice(pick, path)
    data = json.loads(path.read_text())
    assert set(data) == {"model", "backend", "median_ms", "p95_ms", "date"}
    c = load_choice(path)
    assert c.model == "models/yolo26x.engine" and c.backend == "tensorrt" and c.p95_ms == 11.0


def test_table_marks_pick() -> None:
    res = [r("yolo26x", 31.0), r("yolo26l", 20.0)]
    pick = choose(res, CANDS, 25)
    t = table(res, pick, 25)
    assert "yolo26l" in t and "<- picked" in t.splitlines()[-1]
