"""SentinelApp: builds the core, loads blocks, opens both windows, runs the UI tick.

The UI tick (UI_HZ) does, in order: ``safety.ui_alive()``, dead-man/drive
update, one ``StateStore.snapshot()``, ``on_state`` for every block, then
both windows. Nothing in the UI touches a socket.
"""

from __future__ import annotations

import sys

from PySide6.QtCore import QCoreApplication, QEvent, QObject, Qt, QTimer
from PySide6.QtGui import QKeyEvent
from PySide6.QtWidgets import QApplication

from sentinel_command import settings
from sentinel_command.blocks.base import Block, BlockContext
from sentinel_command.blocks.registry import load_blocks
from sentinel_command.core.commands import CommandBus
from sentinel_command.core.events import Alert, EventLog
from sentinel_command.core.link import Link
from sentinel_command.core.safety import Safety
from sentinel_command.core.state import StateStore, VehicleState
from sentinel_command.ui.control_window import DRIVE_KEYS, ControlWindow
from sentinel_command.ui.monitor_window import MonitorWindow
from sentinel_command.ui.pages.settings_page import LinkConfig
from sentinel_command.ui.style import STYLE
from sentinel_command.ui.widgets.status_strip import vehicle_alerts


class KeyRouter(QObject):
    """App-wide key filter: Space = All stop in either window; W/A/S/D go to
    the controls window only while it is the active window."""

    def __init__(self, app: SentinelApp) -> None:
        super().__init__()
        self.app = app

    def eventFilter(self, obj: QObject, event: QEvent) -> bool:  # noqa: N802
        t = event.type()
        if t not in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease):
            return False
        if not isinstance(event, QKeyEvent):
            return False
        key = event.key()
        ours = QApplication.activeWindow() in (self.app.monitor, self.app.controls)
        if key == Qt.Key.Key_Space and ours:
            if t == QEvent.Type.KeyPress and not event.isAutoRepeat():
                self.app.commands.all_stop("Space")
            return True
        if key in DRIVE_KEYS and self.app.controls.isActiveWindow():
            if not event.isAutoRepeat():
                self.app.controls.set_key(key, t == QEvent.Type.KeyPress)
            return True
        return False


class SentinelApp:
    def __init__(self, qapp: QApplication, link_config: LinkConfig | None = None) -> None:
        self.qapp = qapp
        self.shutting_down = False
        qapp.setQuitOnLastWindowClosed(False)
        qapp.setStyleSheet(STYLE)

        self.events = EventLog()
        self.store = StateStore()
        self.safety = Safety(self.events)
        self.commands = CommandBus(self.store, self.safety, self.events)
        self.link_config = link_config or LinkConfig.load()
        self.link = self._make_link(self.link_config)

        self.blocks: list[Block] = load_blocks()
        self.ctx = BlockContext(self.commands, self.events, settings, self.store)
        self._failed_blocks: set[str] = set()
        for b in self.blocks:
            b.start(self.ctx)

        self.monitor = MonitorWindow(self)
        self.controls = ControlWindow(self)
        self.keys = KeyRouter(self)
        qapp.installEventFilter(self.keys)

        self.timer = QTimer()
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.setInterval(int(1000 / settings.UI_HZ))
        self.timer.timeout.connect(self.tick)
        qapp.aboutToQuit.connect(self.shutdown)

    def _make_link(self, cfg: LinkConfig) -> Link:
        return Link(self.store, self.commands, self.events, vehicle_ip=cfg.vehicle_ip,
                    control_port=cfg.control_port, telemetry_port=cfg.telemetry_port)

    # --- lifecycle --------------------------------------------------------------------
    def start(self) -> None:
        self.monitor.show()
        self.controls.show()
        self.qapp.processEvents()       # windows up before the heartbeat starts
        self.safety.ui_alive()
        try:
            self.link.start()
        except OSError as e:
            self.events.alert("link", f"cannot open telemetry port {self.link_config.telemetry_port}: {e}")
        self.timer.start()
        self.events.info("app", "started (viewing only: press Take control to drive)")

    def shutdown(self) -> None:
        if self.shutting_down:
            return
        self.shutting_down = True
        self.timer.stop()
        self.qapp.removeEventFilter(self.keys)
        self.monitor.save_geometry()
        self.controls.save_geometry()
        for b in self.blocks:
            try:
                b.stop()
            except Exception as e:  # noqa: BLE001 - a broken block must not block exit
                print(f"block {b.key} stop failed: {e}", file=sys.stderr)
        self.link.stop()          # rule 6: three stop packets, then close
        self.controls.close()

    def reconnect(self, cfg: LinkConfig) -> None:
        """Settings page: apply new IP / ports."""
        self.link.stop()
        self.link_config = cfg
        self.link = self._make_link(cfg)
        self.link.start()

    def block(self, key: str) -> Block | None:
        return next((b for b in self.blocks if b.key == key), None)

    def nav_source(self) -> str:
        return str(getattr(self.block("nav"), "source_spec", settings.NAV_SOURCE))

    def set_nav_source(self, spec: str) -> None:
        """Settings page: switch the nav source live."""
        nav = self.block("nav")
        if nav is not None and hasattr(nav, "set_source"):
            nav.set_source(spec)

    def camera_block(self) -> Block | None:
        return self.block("camera")

    def camera_source(self) -> str:
        cam = self.camera_block()
        return str(getattr(cam, "source_spec", settings.CAMERA_SOURCE))

    def set_camera_source(self, spec: str) -> None:
        """Settings page: switch the camera source live."""
        cam = self.camera_block()
        if cam is not None and hasattr(cam, "set_source"):
            cam.set_source(spec)

    def show_controls(self) -> None:
        self.controls.show()
        self.controls.raise_()
        self.controls.activateWindow()

    # --- UI tick ------------------------------------------------------------------------
    def tick(self) -> None:
        self.safety.ui_alive()
        self.controls.update_drive()
        state = self.store.snapshot()
        for b in self.blocks:
            try:
                b.on_state(state)
            except Exception as e:  # noqa: BLE001 - one bad block must not stop the UI
                if b.key not in self._failed_blocks:
                    self._failed_blocks.add(b.key)
                    self.events.alert(b.key, f"on_state failed: {e!r}")
        self.monitor.on_state(state, self.alerts(state))
        self.controls.on_state(state)

    def alerts(self, state: VehicleState) -> list[Alert]:
        """Vehicle alerts plus every block's alerts (blocks such as the camera
        report their own health even when the vehicle link is down)."""
        out = vehicle_alerts(state)
        for b in self.blocks:
            try:
                out += b.alerts(state)
            except Exception:  # noqa: BLE001
                pass
        return out


def main() -> int:
    QCoreApplication.setOrganizationName(settings.ORG_NAME)
    QCoreApplication.setApplicationName(settings.APP_NAME)
    qapp = QApplication.instance() or QApplication(sys.argv)
    qapp.setStyle("Fusion")
    app = SentinelApp(qapp)
    app.start()
    return qapp.exec()
