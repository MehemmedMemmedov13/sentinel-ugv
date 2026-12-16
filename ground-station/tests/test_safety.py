"""The six safety rules, plus a real UDP loop against the fake vehicle."""

from __future__ import annotations

import time

import pytest

from sentinel_command.core import protocol as p
from sentinel_command.core.commands import CommandBus
from sentinel_command.core.events import EventLog
from sentinel_command.core.link import Link
from sentinel_command.core.safety import Safety
from sentinel_command.core.state import StateStore
from sentinel_command.sim.fake_vehicle import FakeVehicle, SimServer


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


class Rig:
    """Core objects on a fake clock, with sent packets captured."""

    def __init__(self) -> None:
        self.clock = Clock()
        self.events = EventLog()
        self.store = StateStore(clock=self.clock)
        self.safety = Safety(self.events, clock=self.clock)
        self.bus = CommandBus(self.store, self.safety, self.events)
        self.sent: list[p.ControlPacket] = []
        self.bus.attach_sender(self.sent.append)

    def telemetry(self) -> None:
        self.store.update_telemetry(p.TelemetryPacket(battery_mv=8200))

    def tick(self, dt: float = 0.033, ui: bool = True, rx: bool = True) -> p.ControlPacket | None:
        self.clock.t += dt
        if ui:
            self.safety.ui_alive()
        if rx:
            self.telemetry()
        return self.bus.build_packet()

    def driving(self) -> None:
        self.bus.take_control()
        self.bus.set_mode(p.Mode.MANUAL)
        self.safety.set_deadman(held=True, focused=True)
        self.bus.set_drive(600, 600)


@pytest.fixture
def rig() -> Rig:
    return Rig()


def test_rule1_all_stop_sends_immediately(rig: Rig) -> None:
    rig.driving()
    pkt = rig.tick()
    assert pkt and pkt.mode == p.Mode.MANUAL and pkt.left == 600
    rig.bus.all_stop()
    assert len(rig.sent) == 1                       # sent without waiting for a tick
    assert rig.sent[0].mode == p.Mode.STOP
    assert (rig.sent[0].left, rig.sent[0].right) == (0, 0)
    nxt = rig.tick()
    assert nxt and nxt.mode == p.Mode.STOP and nxt.left == 0


def test_all_stop_sends_even_if_ui_frozen(rig: Rig) -> None:
    rig.driving()
    rig.tick()
    rig.clock.t += 1.0                               # UI frozen
    rig.bus.all_stop()
    assert len(rig.sent) == 1 and rig.sent[0].mode == p.Mode.STOP


def test_rule2_deadman(rig: Rig) -> None:
    rig.driving()
    assert rig.tick().left == 600
    rig.safety.set_deadman(held=False, focused=True)         # key released
    assert rig.tick().left == 0
    rig.safety.set_deadman(held=True, focused=False)         # focus lost / minimised
    assert rig.tick().left == 0
    rig.safety.set_deadman(held=True, focused=True)
    assert rig.tick().left == 600


def test_rule3_ui_watchdog(rig: Rig) -> None:
    rig.driving()
    assert rig.tick() is not None
    assert rig.tick(dt=0.25, ui=False) is not None           # 250 ms: still alive
    assert rig.tick(dt=0.06, ui=False) is None               # 310 ms: stop sending
    assert any("UI not responding" in e.text for e in rig.events.tail(10))
    assert rig.tick(ui=True) is not None                     # UI back: resumes


def test_rule4_viewing_only(rig: Rig) -> None:
    rig.bus.set_mode(p.Mode.MANUAL)
    rig.bus.door(p.DoorCmd.OPEN)
    rig.bus.set_home()
    rig.safety.set_deadman(True, True)
    rig.bus.set_drive(1000, 1000)
    for _ in range(10):
        pkt = rig.tick()
        assert pkt is not None
        assert (pkt.mode, pkt.left, pkt.right, pkt.door, pkt.flags) == (0, 0, 0, 0, 0)
    rig.bus.take_control()
    pkt = rig.tick()
    assert pkt.flags & p.FLAG_TAKE_CONTROL


def test_rule5_link_lost(rig: Rig) -> None:
    rig.driving()
    assert rig.tick().left == 600
    pkt = rig.tick(dt=0.51, rx=False)                         # no telemetry for 510 ms
    assert pkt.left == 0 and pkt.mode == p.Mode.STOP
    assert any("Link lost" in e.text for e in rig.events.tail(10))
    pkt = rig.tick(rx=True)                                    # link returns
    assert rig.store.link_ok()
    assert pkt.mode == p.Mode.STOP and pkt.left == 0          # nothing restarts on its own
    rig.bus.set_mode(p.Mode.MANUAL)
    rig.bus.set_drive(600, 600)
    assert rig.tick().left == 600


def test_no_drive_before_link(rig: Rig) -> None:
    rig.driving()
    rig.clock.t += 0.03
    rig.safety.ui_alive()
    pkt = rig.bus.build_packet()                               # never had telemetry
    assert pkt.left == 0


def test_door_and_flags_repeat_six_packets(rig: Rig) -> None:
    rig.bus.take_control()
    rig.bus.door(p.DoorCmd.OPEN)
    rig.bus.set_home()
    pkts = [rig.tick() for _ in range(8)]
    assert [x.door for x in pkts] == [1] * 6 + [0] * 2
    assert [bool(x.flags & p.FLAG_SET_HOME) for x in pkts] == [True] * 6 + [False] * 2


def test_every_command_logged(rig: Rig) -> None:
    n = len(rig.events)
    rig.bus.take_control()
    rig.bus.set_mode(p.Mode.MANUAL)
    rig.bus.set_drive(10, 10)
    rig.bus.door(p.DoorCmd.CLOSE)
    rig.bus.set_home()
    rig.bus.all_stop()
    assert len(rig.events) - n == 6


# --- real UDP loop ------------------------------------------------------------------

def wait_for(cond, timeout: float = 3.0, tick=None) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if tick:
            tick()
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_rule6_and_udp_loop_against_fake_vehicle() -> None:
    events = EventLog()
    store = StateStore()
    safety = Safety(events)
    bus = CommandBus(store, safety, events)
    link = Link(store, bus, events, vehicle_ip="127.0.0.1", control_port=0, telemetry_port=0)
    sim = None
    try:
        # bind the app first so the sim knows where to send telemetry
        link.start()
        sim = SimServer(FakeVehicle(now=time.monotonic()), host="127.0.0.1", control_port=0,
                        telemetry_port=link.telemetry_port)
        link.control_port = sim.control_port
        sim.start()

        ui = safety.ui_alive
        assert wait_for(lambda: store.snapshot().link_ok, tick=ui), "no telemetry from sim"

        bus.take_control()
        bus.set_mode(p.Mode.MANUAL)
        safety.set_deadman(True, True)
        bus.set_drive(1000, 1000)
        x0 = sim.vehicle.x
        assert wait_for(lambda: sim.vehicle.x > x0 + 0.05, tick=ui), "vehicle did not move"

        bus.all_stop()
        time.sleep(0.1)
        assert sim.vehicle.speed() == 0
        assert sim.vehicle.mode == p.Mode.STOP

        # resume, then exit: three explicit stop packets must reach the vehicle
        bus.set_mode(p.Mode.MANUAL)
        bus.set_drive(1000, 1000)                    # all stop zeroed the drive
        assert wait_for(lambda: sim.vehicle.speed() > 0, tick=ui)
        before = store.snapshot().tx_count
        link.stop()
        time.sleep(0.1)
        assert sim.vehicle.speed() == 0 and sim.vehicle.mode == p.Mode.STOP
        assert store.snapshot().tx_count - before >= 3
        assert link.sock is None

        snap = store.snapshot()
        assert snap.rx_count > 0 and snap.bad_count == 0
    finally:
        link.stop()
        if sim:
            sim.stop()


def test_ui_freeze_lets_vehicle_failsafe_trip() -> None:
    events = EventLog()
    store = StateStore()
    safety = Safety(events)
    bus = CommandBus(store, safety, events)
    link = Link(store, bus, events, vehicle_ip="127.0.0.1", control_port=0, telemetry_port=0)
    sim = None
    try:
        link.start()
        sim = SimServer(FakeVehicle(now=time.monotonic()), host="127.0.0.1", control_port=0,
                        telemetry_port=link.telemetry_port)
        link.control_port = sim.control_port
        sim.start()
        ui = safety.ui_alive
        assert wait_for(lambda: store.snapshot().link_ok, tick=ui)
        bus.take_control()
        bus.set_mode(p.Mode.MANUAL)
        safety.set_deadman(True, True)
        bus.set_drive(800, 800)
        assert wait_for(lambda: sim.vehicle.speed() > 0, tick=ui)
        # UI freezes: no more ui_alive() ticks -> link stops sending -> vehicle failsafe
        assert wait_for(lambda: sim.vehicle.speed() == 0, timeout=1.5)
        assert sim.vehicle.fault_flags(time.monotonic()) & p.FAULT_LINK_TIMEOUT
        # sim gone -> link reported lost within 0.5 s
        safety.ui_alive()
        sim.stop()
        t0 = time.monotonic()
        assert wait_for(lambda: not store.snapshot().link_ok, timeout=1.0)
        assert time.monotonic() - t0 < 0.6
        sim = None
    finally:
        link.stop()
        if sim:
            sim.stop()


def test_bad_packets_counted() -> None:
    import socket

    events = EventLog()
    store = StateStore()
    safety = Safety(events)
    bus = CommandBus(store, safety, events)
    link = Link(store, bus, events, vehicle_ip="127.0.0.1", control_port=9, telemetry_port=0)
    try:
        link.start()
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        good = p.pack_telemetry(p.TelemetryPacket())
        s.sendto(good[:-1] + bytes([good[-1] ^ 1]), ("127.0.0.1", link.telemetry_port))
        s.sendto(b"junk", ("127.0.0.1", link.telemetry_port))
        s.sendto(good, ("127.0.0.1", link.telemetry_port))
        s.close()
        assert wait_for(lambda: store.snapshot().rx_count == 1 and store.snapshot().bad_count == 2)
    finally:
        link.stop()
