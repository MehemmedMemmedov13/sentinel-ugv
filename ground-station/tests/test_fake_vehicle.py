import math

from sentinel_command.core import protocol as p
from sentinel_command.sim.fake_vehicle import FakeVehicle, Room

DT = 0.02


def drive(v: FakeVehicle, t: float, seconds: float, left: int, right: int,
          mode: int = p.Mode.MANUAL, door: int = 0, send: bool = True) -> float:
    """Run the vehicle for ``seconds`` sending control every 1/30 s if ``send``."""
    end = t + seconds
    next_ctl = t
    while t < end:
        if send and t >= next_ctl:
            v.on_control(p.ControlPacket(mode=mode, left=left, right=right, door=door), t)
            door = 0
            next_ctl += 1 / 30
        t += DT
        v.step(t)
    return t


def test_drives_forward() -> None:
    v = FakeVehicle(now=0.0)
    t = drive(v, 0.0, 1.0, 1000, 1000)
    assert v.x > 1.3
    assert abs(v.y - 1.6) < 1e-6
    assert v.mode == p.Mode.MANUAL and t > 0


def test_stop_mode_does_not_move() -> None:
    v = FakeVehicle(now=0.0)
    drive(v, 0.0, 1.0, 1000, 1000, mode=p.Mode.STOP)
    assert v.x == 1.0


def test_failsafe_400ms() -> None:
    v = FakeVehicle(now=0.0)
    t = drive(v, 0.0, 0.5, 500, 500)
    assert v.speed() > 0
    t = drive(v, t, 0.35, 0, 0, send=False)      # 350 ms silence: still driving
    assert v.speed() > 0
    assert not v.fault_flags(t) & p.FAULT_LINK_TIMEOUT
    x = v.x
    t = drive(v, t, 0.1, 0, 0, send=False)       # past 400 ms
    assert v.speed() == 0
    assert v.fault_flags(t) & p.FAULT_LINK_TIMEOUT
    t2 = drive(v, t, 0.5, 0, 0, send=False)
    assert v.x - x < 0.5 * 0.1 + 1e-6            # stopped no later than 400 ms
    assert t2 > t


def test_obstacle_stops_forward_but_allows_reverse() -> None:
    v = FakeVehicle(now=0.0, x=5.6, y=0.6)       # 0.4 m from the right wall
    t = drive(v, 0.0, 3.0, 1000, 1000)
    assert v.sonar_mm[0] < 150 or v.sonar_mm[1] < 150
    assert v.fault_flags(t) & p.FAULT_OBSTACLE
    assert v.speed() == 0
    x = v.x
    drive(v, t, 0.5, -1000, -1000)
    assert v.x < x


def test_sonar_cap_and_cone() -> None:
    v = FakeVehicle(now=0.0, x=1.0, y=1.6, heading=math.pi)  # facing the left wall, 1 m away
    assert 850 < v.sonar_mm[0] < 950
    v2 = FakeVehicle(now=0.0, x=1.0, y=1.6, heading=0.0)     # facing 3 m of free room
    assert v2.sonar_mm == (1500, 1500)


def test_reverse_speed_limited() -> None:
    v = FakeVehicle(now=0.0, x=3.0)
    t = drive(v, 0.0, 0.5, -1000, -1000)
    assert abs(v.speed()) <= 0.3 * 0.5 + 1e-9
    assert v.fault_flags(t) & p.FAULT_SPEED_LIMITED


def test_door_timing_and_speed_limit() -> None:
    v = FakeVehicle(now=0.0)
    assert v.door_state == p.DoorState.CLOSED
    t = drive(v, 0.0, 0.1, 0, 0, door=p.DoorCmd.OPEN)
    assert v.door_state == p.DoorState.OPENING
    t = drive(v, t, 1.3, 0, 0)
    assert v.door_state == p.DoorState.OPENING     # 1.4 s in
    t = drive(v, t, 0.2, 0, 0)
    assert v.door_state == p.DoorState.OPEN        # 1.6 s in
    t = drive(v, t, 0.5, 1000, 1000)
    assert v.speed() <= 0.3 * 0.5 + 1e-9           # door not closed -> 30 %
    assert v.fault_flags(t) & p.FAULT_SPEED_LIMITED
    t = drive(v, t, 0.1, 0, 0, door=p.DoorCmd.CLOSE)
    assert v.door_state == p.DoorState.CLOSING
    t = drive(v, t, 1.5, 0, 0)
    assert v.door_state == p.DoorState.CLOSED


def test_battery_thresholds() -> None:
    v = FakeVehicle(battery_v=8.2, now=0.0)
    t = drive(v, 0.0, 1.0, 0, 0)
    assert not v.fault_flags(t) & (p.FAULT_LOW_BATTERY | p.FAULT_CRITICAL_BATTERY)

    v = FakeVehicle(battery_v=6.9, now=0.0)
    t = drive(v, 0.0, 0.5, 1000, 1000)
    assert v.fault_flags(t) & p.FAULT_LOW_BATTERY
    assert not v.fault_flags(t) & p.FAULT_CRITICAL_BATTERY
    assert v.speed() > 0

    v = FakeVehicle(battery_v=6.35, now=0.0)
    t = drive(v, 0.0, 0.5, 1000, 1000)
    assert v.fault_flags(t) & p.FAULT_CRITICAL_BATTERY
    assert v.speed() == 0 and v.x == 1.0


def test_battery_drains_faster_while_driving() -> None:
    idle, moving = FakeVehicle(now=0.0, x=0.5), FakeVehicle(now=0.0, x=0.5)
    drive(idle, 0.0, 2.0, 0, 0)
    drive(moving, 0.0, 2.0, 1000, 1000)
    assert moving.battery_rest_v < idle.battery_rest_v < 8.2


def test_telemetry_reports_missing_sensors() -> None:
    v = FakeVehicle(now=0.0)
    v.on_control(p.ControlPacket(), 0.0)
    v.step(0.05)
    pkt = p.unpack_telemetry(p.pack_telemetry(v.telemetry(0.05)))
    for bit in (p.FAULT_RADAR_MISSING, p.FAULT_LIDAR_MISSING, p.FAULT_CAMERA_MISSING):
        assert pkt.fault_flags & bit
    # GPS and compass are simulated now: present, and always flagged as simulated
    assert not pkt.fault_flags & (p.FAULT_GPS_MISSING | p.FAULT_COMPASS_MISSING)
    assert pkt.nav_flags & p.NAV_SIMULATED and pkt.nav_flags & p.NAV_GPS_PRESENT
    assert pkt.lidar_mm == 0
    assert pkt.fix == 0                                   # cold start: no fix yet
    assert pkt.heading_cdeg != p.HEADING_INVALID
    assert pkt.battery_mv == 8200


def test_missing_gps_and_compass_follow_nav_flags() -> None:
    from sentinel_command.sim.fake_vehicle import SimNavConfig

    v = FakeVehicle(now=0.0, nav=SimNavConfig(no_gps=True, no_compass=True))
    v.step(0.05)
    pkt = v.telemetry(0.05)
    assert pkt.fault_flags & p.FAULT_GPS_MISSING and pkt.fault_flags & p.FAULT_COMPASS_MISSING
    assert not pkt.nav_flags & (p.NAV_GPS_PRESENT | p.NAV_COMPASS_PRESENT)
    assert pkt.heading_cdeg == p.HEADING_INVALID and pkt.fix == 0
    assert pkt.nav_flags & p.NAV_SIMULATED


def test_room_collision() -> None:
    r = Room()
    assert r.collides(0.05, 1.0, 0.12)
    assert r.collides(4.3, 1.6, 0.12)   # inside the box
    assert not r.collides(1.0, 1.6, 0.12)


def test_door_survives_zero_dt_steps() -> None:
    # Windows' monotonic clock is coarse: several steps can have dt == 0
    v = FakeVehicle(now=0.0)
    v.on_control(p.ControlPacket(door=p.DoorCmd.OPEN), 0.0)
    v.step(0.0)
    v.step(0.0)
    assert v.door_state == p.DoorState.OPENING
