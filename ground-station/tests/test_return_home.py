"""Return-home state machine with the noisy GPS/compass model, and through the fake vehicle."""

from __future__ import annotations

import math
import random

import pytest

from sentinel_command import settings as S
from sentinel_command.core import geo
from sentinel_command.core import protocol as p
from sentinel_command.sim.fake_vehicle import FakeVehicle, SimNavConfig
from sentinel_command.sim.nav_model import CompassModel, GpsModel, Pose, integrate, skid_steer
from sentinel_command.sim.return_home import ReturnHome, RthInput

HOME = S.SIM_HOME


def simulate(dist: float, bearing_from_home: float, seed: int, limit_s: float = 180.0,
             dt: float = 0.05) -> tuple[str, float | None, float, float]:
    """Robot starts ``dist`` m from home with a random yaw; warm GPS; true home.
    Returns (final state, time to arrival, final true distance, motion after arrival)."""
    rng = random.Random(seed)
    a = math.radians(bearing_from_home)
    pose = Pose(dist * math.sin(a), dist * math.cos(a), rng.uniform(-math.pi, math.pi))
    gps, compass = GpsModel(rng, cold_start_s=0), CompassModel(rng)
    rth = ReturnHome()
    t, cmd, next_u = 0.0, (0, 0), 0.0
    rth.start(t)
    t_arr: float | None = None
    arrived_at: Pose | None = None
    while t < limit_s + 15:
        gps.update(t, pose.e, pose.n)
        if t >= next_u:
            next_u += 1 / S.RTH_UPDATE_HZ
            f = gps.last
            fix = geo.offset_latlon(*HOME, f.e, f.n) if f and f.valid else None
            heading = compass.heading(pose.heading_deg, (abs(cmd[0]) + abs(cmd[1])) / 2)
            cmd = rth.update(RthInput(t, f.t if f else None, fix, f.sats if f else 0, f.hdop if f else None,
                                      heading, True, False, True, HOME))
            if rth.state == "arrived" and t_arr is None:
                t_arr, arrived_at = t, pose
        pose = integrate(pose, *skid_steer(*cmd), dt)
        t += dt
        if t_arr is not None and t > t_arr + 10:
            break
    moved = math.hypot(pose.e - arrived_at.e, pose.n - arrived_at.n) if arrived_at else math.inf
    return rth.state, t_arr, math.hypot(pose.e, pose.n), moved


def test_returns_home_from_all_directions() -> None:
    """10/20/30 m x 8 directions x 5 seeds.

    Every run must reach "arrived" within 3 minutes and then not move at all.
    The true stop point depends on the GPS error at that moment: with CEP 2.5 m
    (sigma 2.1 m per axis) and a 3 m arrival circle, a few percent of stops land
    beyond 6 m. That is the receiver, not the controller, so the 6 m bound is
    checked on >= 95 % of runs and a hard 10 m bound on all of them."""
    results = [(d, a, s, *simulate(d, a, s)) for d in (10, 20, 30) for a in range(0, 360, 45) for s in range(5)]
    for d, a, s, state, t_arr, final, moved in results:
        assert state == "arrived", (d, a, s, state)
        assert t_arr is not None and t_arr <= 180, (d, a, s, t_arr)
        assert moved == 0.0, (d, a, s, moved)                    # no motion after arrived
        assert final < 10.0, (d, a, s, final)
    within = sum(r[5] < 6.0 for r in results) / len(results)
    assert within >= 0.95, f"only {within:.0%} of runs stopped within 6 m"


def run_inputs(rth: ReturnHome, **kw) -> tuple[int, int]:
    base = dict(t=10.0, fix_t=10.0, fix=geo.offset_latlon(*HOME, 0, 20), sats=8, hdop=1.0, heading_deg=0.0,
                compass_ok=True, obstacle=False, nav_simulated=False, home=HOME)
    base.update(kw)
    return rth.update(RthInput(**base))


def test_align_then_drive_signs() -> None:
    rth = ReturnHome()
    rth.start(10.0)
    # robot 20 m north of home facing north: home is behind (180 deg) -> turn in place
    left, right = run_inputs(rth, heading_deg=0.0)
    assert rth.state == "align" and abs(left) == S.RTH_TURN_CMD and left == -right
    # facing almost south (home slightly to the right): drive forward, steer right
    left, right = run_inputs(rth, t=10.2, fix_t=11.0, heading_deg=175.0)
    assert rth.state == "drive" and left > right > 0
    # a big error while driving -> stop and re-align
    assert run_inputs(rth, t=10.4, fix_t=12.0, heading_deg=100.0) == (0, 0) and rth.state == "align"


@pytest.mark.parametrize("kw,reason", [
    (dict(heading_deg=None), "abort:no compass"),
    (dict(compass_ok=False), "abort:no compass"),
    (dict(obstacle=True), "abort:obstacle"),
    (dict(sats=4), "abort:weak fix"),
    (dict(hdop=4.5), "abort:weak fix"),
    (dict(nav_simulated=True), "abort:simulated nav"),
])
def test_abort_reasons(kw: dict, reason: str) -> None:
    rth = ReturnHome(allow_simulated=False)
    rth.start(10.0)
    assert run_inputs(rth, **kw) == (0, 0)
    assert rth.state == reason
    assert run_inputs(rth) == (0, 0)                     # stays aborted: stop and hold
    assert reason in p.RTH_CODES


def test_abort_on_fix_timeout() -> None:
    rth = ReturnHome()
    rth.start(10.0)
    run_inputs(rth)                                       # one good fix at t=10
    run_inputs(rth, t=12.9, fix_t=12.0, fix=None)         # fixes stopped being valid
    assert rth.active
    assert run_inputs(rth, t=13.1, fix_t=13.0, fix=None) == (0, 0)
    assert rth.state == "abort:no fix"


# --- through the fake vehicle ----------------------------------------------------------

def run_vehicle(v: FakeVehicle, t: float, seconds: float, mode: int, dt: float = 0.05) -> float:
    end = t + seconds
    next_ctl = t
    while t < end:
        if t >= next_ctl:
            v.on_control(p.ControlPacket(mode=mode), t)
            next_ctl += 1 / 30
        t += dt
        v.step(t)
    return t


def test_fake_vehicle_returns_home_and_holds() -> None:
    v = FakeVehicle(now=0.0, nav=SimNavConfig(start_offset=(20.0, -10.0), cold_start_s=0, seed=3))
    assert v.home == HOME and v.home_distance() == pytest.approx(math.hypot(20, 10))
    t = run_vehicle(v, 0.0, 3.0, p.Mode.STOP)                 # warm up the fixes
    t = run_vehicle(v, t, 180.0, p.Mode.RETURN_HOME)
    assert v.rth.state == "arrived"
    assert v.home_distance() < 8.0
    x, y = v.x, v.y
    t = run_vehicle(v, t, 5.0, p.Mode.RETURN_HOME)
    assert (v.x, v.y) == (x, y)                                 # never moves again
    assert v.telemetry(t).rth_state == p.RTH_CODES["arrived"]


def test_fake_vehicle_aborts_on_gps_dropout() -> None:
    v = FakeVehicle(now=0.0, nav=SimNavConfig(start_offset=(25.0, 0.0), cold_start_s=0, seed=1,
                                              gps_drop_at=15.0, gps_drop_for=10.0))
    t = run_vehicle(v, 0.0, 3.0, p.Mode.STOP)
    t = run_vehicle(v, t, 11.0, p.Mode.RETURN_HOME)            # driving, still before the dropout
    assert v.rth.active and v.home_distance() < 25.0
    t = run_vehicle(v, t, 5.0, p.Mode.RETURN_HOME)             # dropout at 15 s + 3 s timeout
    assert v.rth.state == "abort:no fix"
    x, y = v.x, v.y
    run_vehicle(v, t, 3.0, p.Mode.RETURN_HOME)
    assert (v.x, v.y) == (x, y) and v.speed() == 0


def test_mode_1_cancels_at_once() -> None:
    v = FakeVehicle(now=0.0, nav=SimNavConfig(start_offset=(15.0, 0.0), cold_start_s=0, seed=2))
    t = run_vehicle(v, 0.0, 3.0, p.Mode.STOP)
    t = run_vehicle(v, t, 4.0, p.Mode.RETURN_HOME)
    assert v.rth.active and v.speed() != 0 or v.rth.state == "align"
    v.on_control(p.ControlPacket(mode=p.Mode.MANUAL), t)
    assert v.rth.state == "idle"
    v.step(t + 0.05)
    assert v.speed() == 0                                       # manual with zero drive


def test_lost_link_stops_and_holds() -> None:
    v = FakeVehicle(now=0.0, nav=SimNavConfig(start_offset=(15.0, 0.0), cold_start_s=0, seed=2))
    t = run_vehicle(v, 0.0, 3.0, p.Mode.STOP)
    t = run_vehicle(v, t, 4.0, p.Mode.RETURN_HOME)
    for k in range(20):                                         # 1 s without control packets
        v.step(t + 0.05 * (k + 1))
    assert v.rth.state == "idle" and v.speed() == 0


def test_set_home_is_mean_of_last_fixes() -> None:
    v = FakeVehicle(now=0.0, nav=SimNavConfig(cold_start_s=0, seed=5))
    t = run_vehicle(v, 0.0, 4.5, p.Mode.STOP)
    first_home = v.home
    assert first_home is not None                               # first good fix became home
    expected = geo.mean_latlon(v.fixes)
    v.on_control(p.ControlPacket(flags=p.FLAG_SET_HOME), t)
    assert v.home == expected and len(v.fixes) == S.RTH_AVG_FIXES
