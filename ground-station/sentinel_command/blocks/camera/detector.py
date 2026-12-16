"""YOLO detector (Ultralytics YOLO26). No Qt in here.

``load()`` picks the model, imports ultralytics lazily and runs one warm-up
inference; ``detect(frame)`` returns ``Detection``s in source-frame pixels,
filtered by the current confidence threshold.

Model choice, in order:
 1. ``models/choice.json`` written by ``tools/pick_model.py`` (benchmarked on this laptop)
 2. no choice file, CUDA present: the first candidate with a TensorRT engine in
    ``models/``, else the first with a ``.pt`` in ``models/``, else the smallest
    candidate's ``.pt`` (downloaded); FP16 on the GPU
 3. no CUDA: ``YOLO_CPU_FALLBACK`` on the CPU, with a loud warning

Detections are advisory only: nothing here may send commands.
Extension point: a fine-tuned model (casualties, camouflage) is just another
``models/*.engine``/``*.pt`` named in ``choice.json``.
"""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from sentinel_command import settings

Log = Callable[[str, str], None]
PROJECT_ROOT = Path(__file__).resolve().parents[3]
INSTALL_HINT = "pip install -e .[vision] (install CUDA torch from pytorch.org first)"


class DetectorUnavailable(RuntimeError):
    """YOLO cannot run (ultralytics missing, model missing...). Video still runs."""


@dataclass(frozen=True)
class Detection:
    x1: float
    y1: float
    x2: float
    y2: float
    cls_id: int
    label: str
    conf: float

    @property
    def width(self) -> float:
        return self.x2 - self.x1

    @property
    def height(self) -> float:
        return self.y2 - self.y1

    def area_fraction(self, frame_w: int, frame_h: int) -> float:
        return max(0.0, self.width) * max(0.0, self.height) / float(frame_w * frame_h)


@dataclass(frozen=True)
class ModelChoice:
    model: str          # path relative to the project root (or absolute)
    backend: str        # "tensorrt" | "pytorch"
    median_ms: float = 0.0
    p95_ms: float = 0.0
    date: str = ""

    @property
    def path(self) -> Path:
        p = Path(self.model)
        return p if p.is_absolute() else PROJECT_ROOT / p


def resolve(path: str) -> Path:
    p = Path(path)
    return p if p.is_absolute() else PROJECT_ROOT / p


def load_choice(path: str | Path = settings.YOLO_CHOICE_FILE) -> ModelChoice | None:
    p = resolve(str(path))
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
        return ModelChoice(str(data["model"]), str(data.get("backend", "pytorch")),
                           float(data.get("median_ms", 0)), float(data.get("p95_ms", 0)),
                           str(data.get("date", "")))
    except (OSError, ValueError, KeyError, TypeError):
        return None


def _np(x: Any) -> np.ndarray:
    """Tensor or array -> numpy."""
    if hasattr(x, "cpu"):
        x = x.cpu()
    if hasattr(x, "numpy"):
        x = x.numpy()
    return np.asarray(x)


def _nolog(_level: str, _text: str) -> None:
    pass


def precision_kwargs(half: bool) -> dict[str, Any]:
    """FP16 flag for ``predict``/``export``. Ultralytics >= 8.4 replaced the
    deprecated ``half=True`` with ``quantize=16``; older versions take ``half``."""
    try:
        from ultralytics.cfg import DEFAULT_CFG_DICT
    except ImportError:
        return {"half": half}
    if "quantize" in DEFAULT_CFG_DICT:
        return {"quantize": 16} if half else {}
    return {"half": half}


class Detector:
    def __init__(self, *, conf: float = settings.YOLO_CONF, imgsz: int = settings.YOLO_IMGSZ,
                 half: bool = settings.YOLO_HALF, device: int | str = settings.YOLO_DEVICE,
                 choice_file: str = settings.YOLO_CHOICE_FILE, model: Any = None,
                 log: Log = _nolog) -> None:
        """``model`` injects a ready model object (tests); otherwise ``load()`` builds one."""
        self.conf = conf
        self.imgsz, self.half, self.device = imgsz, half, device
        self.choice_file = choice_file
        self.model = model
        self.log = log
        self.name = "injected" if model is not None else ""
        self.backend = "custom" if model is not None else ""
        self.on_cpu = False
        self.warmup_ms = 0.0
        self.loaded = False
        self._lock = threading.Lock()
        self._precision: dict[str, Any] | None = None

    @property
    def description(self) -> str:
        """e.g. "yolo26x (TensorRT)"."""
        nice = {"tensorrt": "TensorRT", "pytorch": "PyTorch", "cpu": "CPU"}.get(self.backend, self.backend)
        return f"{self.name} ({nice})" if self.name else "-"

    # --- loading ------------------------------------------------------------------------
    def load(self) -> None:
        """Import ultralytics, pick and load the model, run one warm-up inference.
        Calling it again (e.g. after a camera source switch) is a no-op."""
        if self.loaded:
            return
        if self.model is None:
            try:
                from ultralytics import YOLO
            except ImportError as e:
                raise DetectorUnavailable(f"ultralytics not installed: {INSTALL_HINT}") from e
            path, backend = self._pick_model()
            try:
                self.model = YOLO(str(path), task="detect")
            except Exception as e:  # noqa: BLE001 - corrupt engine, wrong TensorRT version...
                raise DetectorUnavailable(f"cannot load {path.name}: {e}") from e
            self.name, self.backend = path.stem, backend
        t0 = time.perf_counter()
        try:
            self.detect(np.zeros((settings.CAMERA_HEIGHT, settings.CAMERA_WIDTH, 3), np.uint8))
        except Exception as e:  # noqa: BLE001
            raise DetectorUnavailable(f"warm-up failed: {e}") from e
        self.warmup_ms = (time.perf_counter() - t0) * 1000
        self.loaded = True
        self.log("info", f"YOLO model loaded: {self.description}, warm-up {self.warmup_ms:.0f} ms")

    def _pick_model(self) -> tuple[Path, str]:
        cuda = _cuda_available()
        if not cuda:
            self.on_cpu, self.device, self.half = True, "cpu", False
            path = PROJECT_ROOT / "models" / f"{settings.YOLO_CPU_FALLBACK}.pt"
            self.log("alert", f"NO CUDA GPU: YOLO runs on the CPU with {path.stem} (slow). "
                              "Install CUDA torch from pytorch.org.")
            return path, "cpu"
        choice = load_choice(self.choice_file)
        if choice is not None and choice.path.exists():
            return choice.path, choice.backend
        if choice is not None:
            self.log("warn", f"{self.choice_file} names {choice.model}, which is missing")
        models = PROJECT_ROOT / "models"
        for ext, backend in ((".engine", "tensorrt"), (".pt", "pytorch")):
            for cand in settings.YOLO_CANDIDATES:
                p = models / f"{cand}{ext}"
                if p.exists():
                    self.log("warn", f"no {self.choice_file}: using {p.name}. Run tools/pick_model.py once.")
                    return p, backend
        p = models / f"{settings.YOLO_CANDIDATES[-1]}.pt"
        self.log("warn", f"no {self.choice_file} and no local model: downloading {p.name}. "
                         "Run tools/pick_model.py once.")
        return p, "pytorch"

    # --- inference ------------------------------------------------------------------------
    def detect(self, frame: np.ndarray) -> list[Detection]:
        """Detections in ``frame`` pixels with conf >= the current threshold."""
        if self.model is None:
            raise DetectorUnavailable("detector not loaded")
        conf = float(self.conf)
        if self._precision is None:
            self._precision = precision_kwargs(self.half) if self.backend != "custom" else {"half": self.half}
        with self._lock:
            results = self.model.predict(frame, imgsz=self.imgsz, conf=conf, device=self.device,
                                         verbose=False, **self._precision)
        if not results:
            return []
        r = results[0]
        boxes = getattr(r, "boxes", None)
        if boxes is None or len(boxes) == 0:
            return []
        names = getattr(r, "names", None) or getattr(self.model, "names", {}) or {}
        xyxy, confs, classes = _np(boxes.xyxy), _np(boxes.conf), _np(boxes.cls)
        h, w = frame.shape[:2]
        out: list[Detection] = []
        for (x1, y1, x2, y2), c, k in zip(xyxy, confs, classes):
            if c < conf:
                continue
            k = int(k)
            out.append(Detection(float(np.clip(x1, 0, w)), float(np.clip(y1, 0, h)),
                                 float(np.clip(x2, 0, w)), float(np.clip(y2, 0, h)),
                                 k, str(names.get(k, k)), float(c)))
        return out


def _cuda_available() -> bool:
    try:
        import torch
    except ImportError:
        return False
    return bool(torch.cuda.is_available())
