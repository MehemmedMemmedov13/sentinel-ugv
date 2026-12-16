"""Camera block offscreen, against the fake ESP32-CAM: frames reach CameraView,
state goes live, killing the camera shows "Camera lost" and clears the view,
restarting it brings video back. YOLO is a fake: no ultralytics, no GPU."""

from __future__ import annotations

import time

import numpy as np
import pytest
from PySide6.QtCore import QCoreApplication, QSettings
from PySide6.QtWidgets import QWidget

from sentinel_command import settings
from sentinel_command.blocks.base import BlockContext
from sentinel_command.blocks.camera.block import CameraBlock, status_line
from sentinel_command.blocks.camera.detector import Detection, DetectorUnavailable
from sentinel_command.core.commands import CommandBus
from sentinel_command.core.events import EventLog
from sentinel_command.core.safety import Safety
from sentinel_command.core.state import StateStore, VehicleState

pytest.importorskip("cv2")
from sentinel_command.sim.fake_camera import FakeCamera  # noqa: E402


class FakeDetector:
    description = "fake26x (TensorRT)"
    on_cpu = False

    def __init__(self, fail: bool = False) -> None:
        self.conf = 0.5
        self.fail = fail

    def load(self) -> None:
        if self.fail:
            raise DetectorUnavailable("ultralytics not installed: pip install -e .[vision]")

    def detect(self, frame: np.ndarray) -> list[Detection]:
        time.sleep(0.005)
        h, w = frame.shape[:2]                      # a person covering 25 % of the frame
        return [Detection(w / 4, h / 4, 3 * w / 4, 3 * h / 4, 0, "person", 0.9)]


@pytest.fixture
def qsettings(tmp_path):
    QCoreApplication.setOrganizationName("SentinelTest")
    QCoreApplication.setApplicationName("SentinelCameraTest")
    QSettings.setDefaultFormat(QSettings.Format.IniFormat)
    QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, str(tmp_path))
    q = QSettings()
    q.clear()
    return q


def make_ctx() -> BlockContext:
    events = EventLog()
    store = StateStore()
    bus = CommandBus(store, Safety(events), events)
    return BlockContext(bus, events, settings, store)


def start_block(qtbot, spec: str, detector) -> tuple[CameraBlock, BlockContext, QWidget]:
    QSettings().setValue("camera/source", spec)
    block = CameraBlock(make_detector=lambda: detector)
    ctx = make_ctx()
    block.start(ctx)
    host = QWidget()
    qtbot.addWidget(host)
    block.live_panel(host)
    block.controls(host)
    host.resize(640, 480)
    host.show()
    return block, ctx, host


def alert_texts(block: CameraBlock) -> list[str]:
    return [a.text for a in block.alerts(VehicleState())]


def test_esp32cam_live_lost_and_back(qtbot, qsettings) -> None:
    cam = FakeCamera("pattern", port=0).start()
    port = cam.port
    block, ctx, _ = start_block(qtbot, f"esp32cam:127.0.0.1:{port}", FakeDetector())
    try:
        # frames with their boxes reach the view; state is live
        qtbot.waitUntil(lambda: block.view.frame is not None and bool(block.view.detections), timeout=5000)
        qtbot.waitUntil(lambda: block.cam_status.get("state") == "live", timeout=3000)
        assert block.view.frame.width() == 640 and block.view.frame.height() == 480
        box, label, conf = block.view.detections[0]
        assert label == "person" and box.width() == pytest.approx(320)
        qtbot.waitUntil(lambda: "Person ahead" in alert_texts(block), timeout=2000)
        qtbot.waitUntil(lambda: bool(block.cam_status.get("yolo_ready")), timeout=2000)
        assert "fake26x (TensorRT)" in block._status_label.text()

        # kill the camera: "Camera lost" within 1.5 s, view cleared
        cam.stop()
        t0 = time.monotonic()
        qtbot.waitUntil(lambda: "Camera lost" in alert_texts(block), timeout=3000)
        assert time.monotonic() - t0 < 1.5
        assert block.view.frame is None and block.view.detections == []
        assert "Person ahead" not in alert_texts(block)

        # restart it on the same port: video comes back without touching the block
        cam = FakeCamera("pattern", port=port).start()
        qtbot.waitUntil(lambda: block.cam_status.get("state") == "live", timeout=6000)
        qtbot.waitUntil(lambda: block.view.frame is not None, timeout=3000)
        texts = [e.text for e in ctx.events.tail(200)]
        assert any(t.startswith("camera opened") for t in texts)
        assert any(t.startswith("camera lost") for t in texts)
        assert any(t.startswith("camera reconnected") for t in texts)
        # advisory only: the camera block never sent a single command
        assert not [e for e in ctx.events.tail(500) if e.source == "command"]
        assert ctx.store.snapshot().tx_count == 0
    finally:
        block.stop()
        cam.stop()


def test_yolo_unavailable_video_continues(qtbot, qsettings) -> None:
    block, ctx, _ = start_block(qtbot, "pattern", FakeDetector(fail=True))
    try:
        qtbot.waitUntil(lambda: block.view.frame is not None, timeout=3000)
        qtbot.waitUntil(lambda: "YOLO off: ultralytics not installed" in alert_texts(block), timeout=3000)
        assert block.view.detections == []
        assert any("YOLO off" in e.text for e in ctx.events.tail(50))
    finally:
        block.stop()


def test_yolo_toggle_off_drops_boxes(qtbot, qsettings) -> None:
    block, _, _ = start_block(qtbot, "pattern", FakeDetector())
    try:
        qtbot.waitUntil(lambda: bool(block.view.detections), timeout=4000)
        block.yolo_box.setChecked(False)
        qtbot.wait(300)
        qtbot.waitUntil(lambda: block.view.frame is not None and block.view.detections == [], timeout=2000)
        assert "Person ahead" not in alert_texts(block)
        assert QSettings().value("camera/yolo") in (False, "false")
    finally:
        block.stop()


def test_bad_source_reports_lost(qtbot, qsettings) -> None:
    block, _, _ = start_block(qtbot, "esp32cam:127.0.0.1:1", None)
    try:
        qtbot.waitUntil(lambda: "Camera lost" in alert_texts(block), timeout=5000)
    finally:
        block.stop()


def test_status_line_format() -> None:
    st = {"cam_fps": 18.2, "yolo_fps": 17.9, "infer_ms": 11.63, "model": "yolo26x (TensorRT)",
          "yolo_ready": True, "yolo_enabled": True}
    assert status_line(st) == "cam 18 fps · yolo 18 fps · 11.6 ms · yolo26x (TensorRT)"
    assert status_line({**st, "yolo_enabled": False}) == "cam 18 fps · YOLO off"


def test_vehicle_camera_fault_is_ignored(qsettings) -> None:
    from sentinel_command.core import protocol as p

    block = CameraBlock()
    block.cam_status = {"state": "live"}
    state = VehicleState(fault_flags=p.FAULT_CAMERA_MISSING, has_telemetry=True)
    assert block.alerts(state) == []
