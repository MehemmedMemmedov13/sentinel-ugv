"""Nav block offscreen: the real app against the fake vehicle (UDP), plus focused block tests."""

from __future__ import annotations

import time

import pytest
from PySide6.QtCore import QCoreApplication, QSettings
from PySide6.QtWidgets import QApplication, QWidget

from sentinel_command import settings
from sentinel_command.blocks.base import BlockContext
from sentinel_command.blocks.nav.block import NavBlock
from sentinel_command.blocks.nav.map_view import MapData, NavMapView, pick_scale
from sentinel_command.core import protocol as p
from sentinel_command.core.commands import CommandBus
from sentinel_command.core.events import EventLog
from sentinel_command.core.safety import Safety
from sentinel_command.core.state import StateStore
from sentinel_command.sim.fake_vehicle import FakeVehicle, SimNavConfig, SimServer
from sentinel_command.ui.app import SentinelApp
from sentinel_command.ui.pages.settings_page import LinkConfig


@pytest.fixture
def qsettings(tmp_path):
    QCoreApplication.setOrganizationName("SentinelTest")
    QCoreApplication.setApplicationName("SentinelNavTest")
    QSettings.setDefaultFormat(QSettings.Format.IniFormat)
    QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, str(tmp_path))
    q = QSettings()
    q.clear()
    q.setValue("camera/source", "pattern")         # no webcam, no YOLO in tests
    q.setValue("camera/yolo", False)
    q.sync()
    return q


def test_app_return_home_against_fake_vehicle(qtbot, qsettings) -> None:
    vehicle = FakeVehicle(now=time.monotonic(), nav=SimNavConfig(start_offset=(15.0, 0.0), cold_start_s=0, seed=4))
    sim = SimServer(vehicle, host="127.0.0.1", control_port=0, telemetry_port=0, time_scale=8.0)
    app = SentinelApp(QApplication.instance(), LinkConfig("127.0.0.1", sim.control_port, 0))
    nav: NavBlock = app.block("nav")                       # type: ignore[assignment]
    asked: list[str] = []
    nav.confirm = lambda title, text: asked.append(title) or True
    try:
        app.start()
        sim.telemetry_port = app.link.telemetry_port
        sim.start()
        qtbot.waitUntil(lambda: nav.model.fix_ok(), timeout=5000)
        qtbot.wait(300)

        # the map shows the robot east of home, and SIMULATED NAV is on
        md = nav.map_data()
        assert md.home_set and md.simulated and md.robot is not None
        e, n = md.robot
        assert 8 < e < 22 and abs(n) < 7, md.robot
        assert "SIMULATED NAV" in app.monitor.strip.chip_texts
        assert nav.view is app.monitor.live.tiles["bottom_right"].body

        # viewing only: Return home stays disabled until Take control
        qtbot.wait(300)
        assert not nav.rth_btn.isEnabled() and "Take control" in nav.reason_label.text()
        app.commands.take_control()
        qtbot.waitUntil(lambda: nav.rth_btn.isEnabled(), timeout=3000)
        nav.rth_btn.click()
        assert asked == ["Return home"]
        qtbot.waitUntil(lambda: app.store.snapshot().rth_name in ("align", "drive"), timeout=3000)
        qtbot.waitUntil(lambda: any(t.startswith("Return home: ") for t in app.monitor.strip.chip_texts),
                        timeout=2000)
        qtbot.waitUntil(lambda: app.store.snapshot().rth_name == "arrived", timeout=40000)
        assert vehicle.home_distance() < 8.0

        # the nav block sent only "take control" (test) and "mode Return home" (click): no drive
        cmds = [e.text for e in app.events.tail(1000) if e.source == "command"]
        assert "mode Return home" in cmds
        assert not [c for c in cmds if c.startswith("drive")]
    finally:
        app.shutdown()
        app.monitor.close()
        sim.stop()


# --- focused block tests (telemetry fed straight from a FakeVehicle) ---------------------------

class Rig:
    def __init__(self, qtbot, nav_cfg: SimNavConfig) -> None:
        self.events = EventLog()
        self.store = StateStore()
        self.bus = CommandBus(self.store, Safety(self.events), self.events)
        self.ctx = BlockContext(self.bus, self.events, settings, self.store)
        self.vehicle = FakeVehicle(now=0.0, nav=nav_cfg)
        self.t = 0.0
        self.asked: list[str] = []
        self.answer = True
        self.block = NavBlock(confirm=lambda title, text: self.asked.append(title) or self.answer)
        self.block.start(self.ctx)
        self.host = QWidget()
        qtbot.addWidget(self.host)
        self.block.live_panel(self.host)
        self.block.controls(self.host)

    def run(self, seconds: float, mode: int = p.Mode.STOP) -> None:
        end = self.t + seconds
        while self.t < end:
            self.vehicle.on_control(p.ControlPacket(mode=mode), self.t)
            self.t += 0.1
            self.vehicle.step(self.t)
            self.store.update_telemetry(self.vehicle.telemetry(self.t))
            self.block.on_state(self.store.snapshot())

    def chips(self) -> list[str]:
        return [a.text for a in self.block.alerts(self.store.snapshot())]


def test_no_compass_disables_return_home(qtbot, qsettings) -> None:
    rig = Rig(qtbot, SimNavConfig(start_offset=(10.0, 0.0), cold_start_s=0, no_compass=True, seed=1))
    try:
        rig.run(3.0)
        assert "Compass missing" in rig.chips() and "SIMULATED NAV" in rig.chips()
        assert not rig.block.rth_btn.isEnabled()
        assert "compass missing" in rig.block.reason_label.text()
        rig.block.on_return_home()                                  # even a forced click does nothing
        assert not [e for e in rig.events.tail(50) if e.source == "command"]
        assert rig.block.map_data().heading_deg is None
    finally:
        rig.block.stop()


def test_uncalibrated_and_no_gps(qtbot, qsettings) -> None:
    rig = Rig(qtbot, SimNavConfig(cold_start_s=0, uncalibrated=True, seed=2))
    rig.run(3.0)
    assert "Compass not calibrated" in rig.chips() and not rig.block.rth_btn.isEnabled()
    rig.block.stop()
    rig2 = Rig(qtbot, SimNavConfig(no_gps=True, seed=2))
    rig2.run(2.0)
    assert "GPS not detected" in rig2.chips()
    assert rig2.block.map_data().robot is None
    rig2.block.stop()


def test_set_home_needs_confirmation_when_replacing(qtbot, qsettings) -> None:
    rig = Rig(qtbot, SimNavConfig(cold_start_s=0, seed=3))
    try:
        rig.run(4.0)
        assert rig.block.model.home is not None                     # first good fix became home
        rig.bus.take_control()
        rig.run(0.2)
        rig.answer = False
        rig.block.on_set_home()
        assert rig.asked == ["Set home"]
        assert not [e for e in rig.events.tail(50) if e.text == "set home"]
        rig.answer = True
        rig.block.on_set_home()
        assert [e for e in rig.events.tail(50) if e.text == "set home"]
    finally:
        rig.block.stop()


def test_block_never_sends_drive(qtbot, qsettings, monkeypatch) -> None:
    rig = Rig(qtbot, SimNavConfig(start_offset=(12.0, 5.0), cold_start_s=0, seed=6))
    monkeypatch.setattr(rig.bus, "set_drive", lambda *a: (_ for _ in ()).throw(AssertionError("drive!")))
    try:
        rig.bus.take_control()
        rig.run(3.0)
        assert rig.block.rth_btn.isEnabled()
        rig.block.rth_btn.click()
        rig.run(30.0, mode=rig.bus.mode)                             # vehicle drives itself
        assert rig.store.snapshot().rth_name in ("align", "drive", "arrived")
    finally:
        rig.block.stop()


def test_alerts_logged_once(qtbot, qsettings) -> None:
    rig = Rig(qtbot, SimNavConfig(start_offset=(5.0, 0.0), cold_start_s=0, seed=7))
    try:
        rig.run(5.0)
        sims = [e for e in rig.events.tail(500) if e.source == "nav" and e.text == "SIMULATED NAV"]
        assert len(sims) == 1
    finally:
        rig.block.stop()


def test_replay_source_plays_a_recorded_run(qtbot, qsettings, tmp_path) -> None:
    # record a short run with the vehicle source, then replay it
    rig = Rig(qtbot, SimNavConfig(start_offset=(6.0, 0.0), cold_start_s=0, seed=8))
    rig.run(3.0)
    path = rig.block.recorder.csv_path
    rig.block.stop()
    assert path.exists()
    events = EventLog()
    store = StateStore()
    ctx = BlockContext(CommandBus(store, Safety(events), events), events, settings, store)
    QSettings().setValue("nav/source", f"replay:{path}")
    block = NavBlock(confirm=lambda *a: True)
    block.start(ctx)
    host = QWidget()
    qtbot.addWidget(host)
    block.live_panel(host)
    block.controls(host)
    try:
        qtbot.waitUntil(lambda: block.model.sample is not None and block.model.fix_ok(), timeout=4000)
        block.on_state(store.snapshot())
        assert "SIMULATED NAV" in [a.text for a in block.alerts(store.snapshot())]   # flag survives replay
        assert block.recorder is None                                                 # replays are not re-recorded
        assert not block.rth_btn.isEnabled()                                          # no vehicle: no RTH
        assert block.home_btn.text() == "Set local home"
    finally:
        block.stop()


def test_map_scale_and_widget(qtbot) -> None:
    assert pick_scale(3) == 1 and pick_scale(15) == 5 and pick_scale(30) == 10 and pick_scale(500) == 50
    view = NavMapView()
    qtbot.addWidget(view)
    view.resize(400, 300)
    view.set_data(MapData(robot=(15.0, 0.0), heading_deg=270.0, accuracy_m=2.5, home_set=True,
                          home_dist_bearing=(15.0, 270.0), simulated=True, fix_text="fix 3D"))
    assert view.metres_per_division() == 10                # 15 m + 2.5 m accuracy needs > 4 x 5 m
    view.zoom_steps = 1
    assert view.metres_per_division() == 5
    view.recentre()
    assert view.metres_per_division() == 10
    view.set_heading_up(True)
    p_east = view.to_px(10, 0, 1.0)                       # heading 270: east points down in heading-up
    assert p_east.y() > view.height() / 2
    view.grab()                                            # paints without errors
