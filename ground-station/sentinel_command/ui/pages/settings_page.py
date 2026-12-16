"""Settings page: vehicle IP and ports, saved to QSettings, applied on reconnect."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from PySide6.QtCore import QSettings
from PySide6.QtWidgets import (QFormLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QSpinBox,
                               QVBoxLayout, QWidget)

from sentinel_command import settings


@dataclass
class LinkConfig:
    vehicle_ip: str = settings.VEHICLE_IP
    control_port: int = settings.CONTROL_PORT
    telemetry_port: int = settings.TELEMETRY_PORT

    @classmethod
    def load(cls) -> LinkConfig:
        q = QSettings()
        return cls(
            str(q.value("link/vehicle_ip", settings.VEHICLE_IP)),
            int(q.value("link/control_port", settings.CONTROL_PORT)),
            int(q.value("link/telemetry_port", settings.TELEMETRY_PORT)),
        )

    def save(self) -> None:
        q = QSettings()
        q.setValue("link/vehicle_ip", self.vehicle_ip)
        q.setValue("link/control_port", self.control_port)
        q.setValue("link/telemetry_port", self.telemetry_port)


CAMERA_HELP = ("webcam:0 = laptop webcam   ·   esp32cam:<ip> = ESP32-CAM (e.g. esp32cam:192.168.137.50)\n"
               "file:<path> = video file   ·   pattern = test image   ·   "
               "esp32cam:127.0.0.1 = fake ESP32-CAM (python -m sentinel_command.sim.fake_camera)")


NAV_HELP = ("vehicle = GPS/compass in vehicle telemetry (real ESP32-S3 or the fake vehicle)\n"
            "serial:COM5@115200 = nav_bench over USB   ·   serial:COM7@9600 = bare NEO-6M (GPS only)\n"
            "replay:logs/nav/<file>.csv = play a recorded run (looped)")


class SettingsPage(QWidget):
    def __init__(self, current: LinkConfig, on_apply: Callable[[LinkConfig], None],
                 camera_source: str = settings.CAMERA_SOURCE,
                 on_camera_apply: Callable[[str], None] | None = None,
                 nav_source: str = settings.NAV_SOURCE,
                 on_nav_apply: Callable[[str], None] | None = None,
                 parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.on_apply = on_apply
        self.on_camera_apply = on_camera_apply
        self.on_nav_apply = on_nav_apply
        self.ip = QLineEdit(current.vehicle_ip, self)
        self.cport = QSpinBox(self)
        self.tport = QSpinBox(self)
        for box, val in ((self.cport, current.control_port), (self.tport, current.telemetry_port)):
            box.setRange(1, 65535)
            box.setValue(val)
        form = QFormLayout()
        form.addRow("Vehicle IP", self.ip)
        form.addRow("Control port (out)", self.cport)
        form.addRow("Telemetry port (in)", self.tport)
        apply = QPushButton("Save and reconnect", self)
        apply.clicked.connect(self._apply)
        self.status = QLabel("", self)
        hint = QLabel("127.0.0.1 = the fake vehicle (python -m sentinel_command.sim).\n"
                      "For the real Sentinel, enter the ESP32-S3's IP.", self)
        hint.setObjectName("placeholderDetail")
        lay = QVBoxLayout(self)
        lay.addLayout(form)
        lay.addWidget(apply)
        lay.addWidget(self.status)
        lay.addWidget(hint)

        # camera source (camera block)
        self.camera = QLineEdit(camera_source, self)
        self.camera.setPlaceholderText("webcam:0")
        cam_apply = QPushButton("Apply", self)
        cam_apply.clicked.connect(self._apply_camera)
        cam_row = QHBoxLayout()
        cam_row.addWidget(self.camera, 1)
        cam_row.addWidget(cam_apply)
        cam_form = QFormLayout()
        cam_form.addRow("Camera source", cam_row)
        self.camera_status = QLabel("", self)
        cam_hint = QLabel(CAMERA_HELP, self)
        cam_hint.setObjectName("placeholderDetail")
        lay.addSpacing(16)
        lay.addLayout(cam_form)
        lay.addWidget(self.camera_status)
        lay.addWidget(cam_hint)

        # nav source (nav block)
        self.nav = QLineEdit(nav_source, self)
        self.nav.setPlaceholderText("vehicle")
        nav_apply = QPushButton("Apply", self)
        nav_apply.clicked.connect(self._apply_nav)
        nav_row = QHBoxLayout()
        nav_row.addWidget(self.nav, 1)
        nav_row.addWidget(nav_apply)
        nav_form = QFormLayout()
        nav_form.addRow("Nav source", nav_row)
        self.nav_status = QLabel("", self)
        nav_hint = QLabel(NAV_HELP, self)
        nav_hint.setObjectName("placeholderDetail")
        lay.addSpacing(16)
        lay.addLayout(nav_form)
        lay.addWidget(self.nav_status)
        lay.addWidget(nav_hint)
        lay.addStretch(1)

    def _apply_nav(self) -> None:
        spec = self.nav.text().strip()
        if not spec or self.on_nav_apply is None:
            return
        self.on_nav_apply(spec)
        self.nav_status.setText(f"Nav source: {spec} (saved)")

    def _apply_camera(self) -> None:
        spec = self.camera.text().strip()
        if not spec or self.on_camera_apply is None:
            return
        self.on_camera_apply(spec)
        self.camera_status.setText(f"Camera source: {spec} (saved)")

    def _apply(self) -> None:
        cfg = LinkConfig(self.ip.text().strip(), self.cport.value(), self.tport.value())
        cfg.save()
        try:
            self.on_apply(cfg)
            self.status.setText(f"Reconnected: control -> {cfg.vehicle_ip}:{cfg.control_port}, "
                                f"telemetry <- :{cfg.telemetry_port}")
        except OSError as e:
            self.status.setText(f"Reconnect failed: {e}")
