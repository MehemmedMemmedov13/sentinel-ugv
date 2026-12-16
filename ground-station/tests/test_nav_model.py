"""Simulator nav model: kinematics, GPS scatter, cold start, dropouts, missing modules."""

from __future__ import annotations

import math
import random
import statistics

import pytest

from sentinel_command.sim.nav_model import CompassModel, GpsModel, Pose, integrate, skid_steer


def drive(pose: Pose, left: int, right: int, seconds: float, dt: float = 0.05) -> Pose:
    v, w = skid_steer(left, right)
    for _ in range(int(round(seconds / dt))):
        pose = integrate(pose, v, w, dt)
    return pose


def test_straight_full_command_10s_is_4_5m() -> None:
    p = drive(Pose(0, 0, math.pi / 2), 1000, 1000, 10.0)
    assert math.hypot(p.e, p.n) == pytest.approx(4.5, rel=0.01)
    assert p.n == pytest.approx(4.5, rel=0.01) and abs(p.e) < 1e-9       # facing north


def test_spin_rate() -> None:
    v, w = skid_steer(-1000, 1000)
    assert v == 0
    expected = 2 * 0.45 / (0.184 * 1.5)                                  # 3.26 rad/s
    assert w == pytest.approx(expected)
    p = drive(Pose(0, 0, 0.0), -1000, 1000, 0.5)       # 1.63 rad, still < pi: no wrap
    assert p.yaw == pytest.approx(expected * 0.5, abs=1e-6)
    assert abs(p.e) < 1e-9 and abs(p.n) < 1e-9


def test_heading_convention() -> None:
    assert Pose(yaw=math.pi / 2).heading_deg == pytest.approx(0)       # north
    assert Pose(yaw=0).heading_deg == pytest.approx(90)                # east
    assert Pose(yaw=-math.pi / 2).heading_deg == pytest.approx(180)


def test_static_scatter_cep_over_10_minutes() -> None:
    gps = GpsModel(random.Random(7), cold_start_s=0, hz=1.0)
    pts = []
    for k in range(600):
        fix = gps.update(float(k), 0.0, 0.0)
        assert fix is not None and fix.valid
        pts.append((fix.e, fix.n))
    cep = statistics.median(math.hypot(e, n) for e, n in pts)
    assert 2.5 * 0.7 <= cep <= 2.5 * 1.3
    # it wanders slowly: 1 s apart the dot moves well under a metre (white noise + slow drift)
    steps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])]
    assert statistics.median(steps) < 0.8


def test_sats_and_hdop_ranges() -> None:
    gps = GpsModel(random.Random(3), cold_start_s=0)
    fixes = [gps.update(float(k), 0, 0) for k in range(300)]
    assert all(6 <= f.sats <= 10 and 0.9 <= f.hdop <= 2.0 for f in fixes)


def test_cold_start_then_settling() -> None:
    gps = GpsModel(random.Random(1), cold_start_s=35, settle_s=30)
    early = [gps.update(float(k), 0, 0) for k in range(35)]
    assert all(f is not None and not f.valid for f in early)
    first = gps.update(35.0, 0, 0)
    assert first.valid
    # first fixes carry ~3x the error on average across seeds
    def mean_err(t_start: float, seed: int) -> float:
        g = GpsModel(random.Random(seed), cold_start_s=35, settle_s=30)
        errs = []
        for k in range(0, 200):
            f = g.update(float(k), 0, 0)
            if f and f.valid and t_start <= k < t_start + 5:
                errs.append(math.hypot(f.e, f.n))
        return statistics.mean(errs)
    early_err = statistics.mean(mean_err(35, s) for s in range(30))
    late_err = statistics.mean(mean_err(150, s) for s in range(30))
    assert early_err > 2.0 * late_err


def test_dropout_window() -> None:
    gps = GpsModel(random.Random(2), cold_start_s=0, drop_at=60, drop_for=20)
    valid = {k: gps.update(float(k), 0, 0).valid for k in range(100)}
    assert valid[59] and not valid[60] and not valid[79] and valid[80]


def test_no_gps() -> None:
    gps = GpsModel(random.Random(2), present=False)
    assert gps.update(0.0, 0, 0) is None and gps.last is None


def test_compass_model() -> None:
    rng = random.Random(4)
    c = CompassModel(rng, noise_deg=0.0, bias_deg=3.0, interference_deg=4.0)
    assert c.heading(90.0, 0) == pytest.approx(93.0)
    assert c.heading(90.0, 1000) == pytest.approx(97.0)
    assert c.heading(359.0, 0) == pytest.approx(2.0)
    assert CompassModel(rng, present=False).heading(10.0) is None
    unc = CompassModel(rng, calibrated=False, noise_deg=0.0, interference_deg=0.0)
    assert unc.heading(0.0) == pytest.approx(25.0)
