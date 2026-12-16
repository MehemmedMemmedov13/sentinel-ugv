"""Pick the YOLO model for this laptop: most accurate whose p95 inference fits the budget.

    python tools/pick_model.py [--budget 25] [--force] [--all] [--pt]

For each candidate in ``settings.YOLO_CANDIDATES`` (most accurate first):
 1. export to TensorRT FP16 at imgsz 640 (``models/<name>.engine``) unless it
    exists (``--force`` re-exports); if the export fails, use ``<name>.pt`` FP16
 2. 20 warm-up runs, then time 200 ``predict()`` calls on a fixed test image
    (median and p95 ms, same call the app makes)
 3. the first candidate with p95 <= budget wins (``--all`` benchmarks every
    candidate for the table anyway)
Writes ``models/choice.json``, which the app's detector loads.

The selection logic (``choose``) is pure and unit-tested; the rest needs a GPU.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import shutil
import statistics
import sys
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sentinel_command import settings  # noqa: E402
from sentinel_command.blocks.camera.detector import precision_kwargs  # noqa: E402

MODELS = ROOT / "models"


@dataclass
class BenchResult:
    name: str             # "yolo26x"
    model: str            # path relative to the project root, e.g. "models/yolo26x.engine"
    backend: str          # "tensorrt" | "pytorch"
    median_ms: float
    p95_ms: float
    ok: bool = True
    error: str = ""


def percentile(values: list[float], q: float) -> float:
    s = sorted(values)
    if not s:
        return float("nan")
    k = (len(s) - 1) * q
    lo, hi = int(k), min(int(k) + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def choose(results: Iterable[BenchResult], candidates: Iterable[str], budget_ms: float) -> BenchResult | None:
    """First candidate (in accuracy order) whose p95 fits the budget. For each
    candidate a TensorRT result is preferred over PyTorch. If none fits, the
    fastest working result is returned (the caller warns)."""
    ok = [r for r in results if r.ok]
    for name in candidates:
        mine = sorted((r for r in ok if r.name == name), key=lambda r: r.backend != "tensorrt")
        for r in mine:
            if r.p95_ms <= budget_ms:
                return r
    return min(ok, key=lambda r: r.p95_ms, default=None)


def write_choice(r: BenchResult, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {"model": r.model, "backend": r.backend, "median_ms": round(r.median_ms, 2),
            "p95_ms": round(r.p95_ms, 2), "date": dt.datetime.now().isoformat(timespec="seconds")}
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def table(results: list[BenchResult], picked: BenchResult | None, budget: float) -> str:
    lines = [f"{'model':<10} {'backend':<9} {'median ms':>9} {'p95 ms':>8}  fits {budget:g} ms",
             "-" * 52]
    for r in results:
        if r.ok:
            mark = "yes" if r.p95_ms <= budget else "no"
            star = "  <- picked" if r is picked else ""
            lines.append(f"{r.name:<10} {r.backend:<9} {r.median_ms:9.1f} {r.p95_ms:8.1f}  {mark}{star}")
        else:
            lines.append(f"{r.name:<10} {r.backend:<9} {'failed':>9}           {r.error[:60]}")
    return "\n".join(lines)


# --- GPU part ---------------------------------------------------------------------------

def test_image():
    """The Ultralytics bus image (people + vehicle) resized to 640x480, else noise."""
    import cv2
    import numpy as np

    try:
        from ultralytics.utils import ASSETS
        img = cv2.imread(str(ASSETS / "bus.jpg"))
    except Exception:  # noqa: BLE001
        img = None
    if img is None:
        img = np.random.default_rng(0).integers(0, 255, (480, 640, 3), dtype=np.uint8)
    return cv2.resize(img, (settings.CAMERA_WIDTH, settings.CAMERA_HEIGHT))


def bench(model_path: Path, backend: str, name: str, img, warmup: int, runs: int) -> BenchResult:
    from ultralytics import YOLO

    rel = model_path.relative_to(ROOT).as_posix()
    try:
        model = YOLO(str(model_path), task="detect")
        kw = dict(imgsz=settings.YOLO_IMGSZ, conf=settings.YOLO_CONF, device=settings.YOLO_DEVICE,
                  verbose=False, **precision_kwargs(settings.YOLO_HALF))
        for _ in range(warmup):
            model.predict(img, **kw)
        times = []
        for _ in range(runs):
            t0 = time.perf_counter()
            model.predict(img, **kw)
            times.append((time.perf_counter() - t0) * 1000)
    except Exception as e:  # noqa: BLE001
        return BenchResult(name, rel, backend, 0, 0, ok=False, error=repr(e))
    return BenchResult(name, rel, backend, statistics.median(times), percentile(times, 0.95))


def ensure_pt(name: str) -> Path:
    """models/<name>.pt, downloaded by Ultralytics if missing."""
    from ultralytics import YOLO

    MODELS.mkdir(exist_ok=True)
    pt = MODELS / f"{name}.pt"
    if not pt.exists():
        model = YOLO(f"{name}.pt")                   # downloads into the working directory
        src = Path(model.ckpt_path) if getattr(model, "ckpt_path", None) else Path(f"{name}.pt")
        shutil.move(str(src), pt)
    return pt


def ensure_engine(name: str, force: bool, say: Callable[[str], None]) -> Path:
    from ultralytics import YOLO

    engine = MODELS / f"{name}.engine"
    if engine.exists() and not force:
        return engine
    pt = ensure_pt(name)
    say(f"  exporting {name} to TensorRT FP16 (takes a few minutes)...")
    out = YOLO(str(pt)).export(format="engine", imgsz=settings.YOLO_IMGSZ, device=settings.YOLO_DEVICE,
                               verbose=False, **precision_kwargs(True))
    out = Path(out)
    if out.resolve() != engine.resolve():
        shutil.move(str(out), engine)
    return engine


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--budget", type=float, default=settings.YOLO_BUDGET_MS, help="p95 budget in ms")
    ap.add_argument("--force", action="store_true", help="re-export TensorRT engines")
    ap.add_argument("--all", action="store_true", help="benchmark every candidate, not just until one fits")
    ap.add_argument("--pt", action="store_true", help="skip TensorRT, benchmark .pt FP16 only")
    ap.add_argument("--runs", type=int, default=settings.YOLO_BENCH_RUNS)
    ap.add_argument("--warmup", type=int, default=settings.YOLO_BENCH_WARMUP)
    args = ap.parse_args(argv)

    try:
        import torch
        import ultralytics  # noqa: F401
    except ImportError as e:
        print(f"missing {e.name}: pip install -e .[vision] (CUDA torch from pytorch.org first)")
        return 2
    if not torch.cuda.is_available():
        print("No CUDA GPU visible to torch: the app will use the CPU fallback "
              f"({settings.YOLO_CPU_FALLBACK}). Nothing to pick.")
        return 1
    print(f"GPU: {torch.cuda.get_device_name(0)} | torch {torch.__version__} | budget p95 <= {args.budget:g} ms")

    img = test_image()
    results: list[BenchResult] = []
    for name in settings.YOLO_CANDIDATES:
        print(f"{name}:")
        r: BenchResult | None = None
        if not args.pt:
            try:
                engine = ensure_engine(name, args.force, print)
                r = bench(engine, "tensorrt", name, img, args.warmup, args.runs)
            except Exception as e:  # noqa: BLE001
                r = BenchResult(name, f"models/{name}.engine", "tensorrt", 0, 0, ok=False, error=repr(e))
            results.append(r)
            print(f"  tensorrt: " + (f"median {r.median_ms:.1f} ms, p95 {r.p95_ms:.1f} ms" if r.ok
                                     else f"FAILED {r.error[:120]}"))
        if r is None or not r.ok:
            pt = ensure_pt(name)
            r = bench(pt, "pytorch", name, img, args.warmup, args.runs)
            results.append(r)
            print(f"  pytorch fp16: " + (f"median {r.median_ms:.1f} ms, p95 {r.p95_ms:.1f} ms" if r.ok
                                         else f"FAILED {r.error[:120]}"))
        if r.ok and r.p95_ms <= args.budget and not args.all:
            break

    picked = choose(results, settings.YOLO_CANDIDATES, args.budget)
    print()
    print(table(results, picked, args.budget))
    if picked is None:
        print("\nNo model could be benchmarked; choice.json not written.")
        return 1
    if picked.p95_ms > args.budget:
        print(f"\nWARNING: nothing fits {args.budget:g} ms; picked the fastest ({picked.name}).")
    out = ROOT / settings.YOLO_CHOICE_FILE
    write_choice(picked, out)
    print(f"\nWrote {out.relative_to(ROOT).as_posix()}: {picked.model} ({picked.backend})")
    return 0


if __name__ == "__main__":
    sys.exit(main())


