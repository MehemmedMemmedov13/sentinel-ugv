"""Monitor window: status strip, sidebar, stacked pages. Closing it exits the app."""

from __future__ import annotations

from typing import TYPE_CHECKING

from PySide6.QtCore import QSettings, Qt
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import (QApplication, QHBoxLayout, QListWidget, QListWidgetItem,
                               QMainWindow, QStackedWidget, QVBoxLayout, QWidget)

from sentinel_command.core.events import Alert
from sentinel_command.core.state import VehicleState
from sentinel_command.ui.pages.diagnostics import DiagnosticsPage
from sentinel_command.ui.pages.live import LivePage
from sentinel_command.ui.pages.logs import LogsPage
from sentinel_command.ui.pages.map import MapPage
from sentinel_command.ui.pages.settings_page import SettingsPage
from sentinel_command.ui.widgets.placeholder import Tile
from sentinel_command.ui.widgets.status_strip import StatusStrip

if TYPE_CHECKING:
    from sentinel_command.ui.app import SentinelApp

SIDEBAR_WIDTH = 170


class MonitorWindow(QMainWindow):
    def __init__(self, app: SentinelApp) -> None:
        super().__init__()
        self.app = app
        self.setWindowTitle("Sentinel Command")
        self.resize(1280, 800)

        self.strip = StatusStrip(self)
        self.strip.all_stop_clicked.connect(lambda: app.commands.all_stop("status strip button"))
        self.strip.controls_clicked.connect(app.show_controls)

        self.sidebar = QListWidget(self)
        self.sidebar.setObjectName("sidebar")
        self.sidebar.setFixedWidth(SIDEBAR_WIDTH)
        self.sidebar.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.sidebar.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.stack = QStackedWidget(self)

        self.live = LivePage(app.blocks)
        self.diagnostics = DiagnosticsPage()
        self.logs = LogsPage(app.events)
        self.settings_page = SettingsPage(app.link_config, app.reconnect,
                                          app.camera_source(), app.set_camera_source,
                                          app.nav_source(), app.set_nav_source)
        self.pages: list[tuple[str, QWidget]] = [
            ("Live", self.live),
            ("Map", MapPage()),
            ("Diagnostics", self.diagnostics),
            ("Logs and replay", self.logs),
            ("Settings", self.settings_page),
        ]
        for block in app.blocks:
            page = block.page(self)
            if page is not None:
                if block.status == "planned":
                    page = Tile(block.title, page, planned=True)
                self.pages.append((block.title, page))
        for title, page in self.pages:
            self.sidebar.addItem(title)
            self.stack.addWidget(page)
        future = QListWidgetItem("Future blocks")
        future.setFlags(Qt.ItemFlag.NoItemFlags)
        self.sidebar.addItem(future)
        self.sidebar.currentRowChanged.connect(self._select)
        self.sidebar.setCurrentRow(0)

        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)
        body.addWidget(self.sidebar)
        body.addWidget(self.stack, 1)
        central = QWidget(self)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        outer.addWidget(self.strip)
        outer.addLayout(body, 1)
        self.setCentralWidget(central)

        geo = QSettings().value("monitor/geometry")
        if geo is not None:
            self.restoreGeometry(geo)

    def _select(self, row: int) -> None:
        if 0 <= row < len(self.pages):
            self.stack.setCurrentIndex(row)

    def show_page(self, title: str) -> None:
        for i, (t, _) in enumerate(self.pages):
            if t == title:
                self.sidebar.setCurrentRow(i)

    def on_state(self, state: VehicleState, alerts: list[Alert]) -> None:
        self.strip.update_state(state, alerts)
        for _, page in self.pages:
            fn = getattr(page, "on_state", None)
            if fn is not None:
                fn(state)

    def save_geometry(self) -> None:
        QSettings().setValue("monitor/geometry", self.saveGeometry())

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802
        self.save_geometry()
        event.accept()
        QApplication.quit()
