"""Start both windows offscreen against the fake vehicle, check the basics, close."""

from __future__ import annotations

import time

from PySide6.QtCore import QCoreApplication, QSettings
from PySide6.QtWidgets import QApplication

from sentinel_command.core import protocol as p
from sentinel_command.sim.fake_vehicle import FakeVehicle, SimServer
from sentinel_command.ui.app import SentinelApp
from sentinel_command.ui.pages.settings_page import LinkConfig


def test_start_and_close(qtbot, tmp_path) -> None:
    QCoreApplication.setOrganizationName("SentinelTest")
    QCoreApplication.setApplicationName("SentinelCommandTest")
    QSettings.setDefaultFormat(QSettings.Format.IniFormat)
    QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, str(tmp_path))
    q = QSettings()
    q.setValue("camera/source", "pattern")    # never open the real webcam in tests
    q.setValue("camera/yolo", False)          # never load a real model in tests
    q.sync()

    sim = SimServer(FakeVehicle(battery_v=7.1, now=time.monotonic()), host="127.0.0.1", control_port=0,
                    telemetry_port=0)
    app = SentinelApp(QApplication.instance(), LinkConfig("127.0.0.1", sim.control_port, 0))
    try:
        app.start()
        sim.telemetry_port = app.link.telemetry_port
        sim.start()
        assert app.monitor.isVisible() and app.controls.isVisible()

        # link goes green
        qtbot.waitUntil(lambda: app.store.snapshot().link_ok, timeout=3000)
        qtbot.wait(150)
        assert app.monitor.strip.link.text().startswith("Link OK")

        # placeholders and live tiles are present
        tiles = app.monitor.live.tiles
        assert not tiles["main"].planned                     # camera block is live now
        assert tiles["bottom_left"].planned and not tiles["bottom_right"].planned   # nav is live
        titles = [t for t, _ in app.monitor.pages]
        assert titles[:5] == ["Live", "Map", "Diagnostics", "Logs and replay", "Settings"]
        assert "Battery" in titles

        # diagnostics shows live raw values
        app.monitor.show_page("Diagnostics")
        qtbot.waitUntil(lambda: app.monitor.diagnostics.value("rx_count") not in ("-", "0"), timeout=2000)
        assert app.monitor.diagnostics.value("battery_mv").startswith("7")

        # viewing only until Take control; then the door works through the bus
        assert app.controls.control_state.text() == "Viewing only"
        app.commands.door(p.DoorCmd.OPEN)
        qtbot.wait(200)
        assert sim.vehicle.door_state == p.DoorState.CLOSED
        app.controls.take.click()
        qtbot.wait(100)
        assert app.controls.control_state.text() == "You have control"
        app.commands.door(p.DoorCmd.OPEN)
        qtbot.waitUntil(lambda: "opening" in app.monitor.strip.door.text(), timeout=2000)

        # All stop button
        app.controls.stop_btn.click()
        assert any("ALL STOP" in e.text for e in app.events.tail(5))
        qtbot.waitUntil(lambda: "ALL STOP" in app.controls.log.toPlainText(), timeout=1000)
    finally:
        app.shutdown()
        app.monitor.close()
        sim.stop()
    assert app.link.sock is None
    assert not app.controls.isVisible()
