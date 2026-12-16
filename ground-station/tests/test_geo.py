import math

import pytest

from sentinel_command.core import geo

BAKU = (40.3777, 49.8920)
M_PER_DEG_LAT = math.radians(1) * geo.EARTH_R_M          # 111 195 m


def test_north_and_east_distances() -> None:
    lat, lon = BAKU
    assert geo.haversine_m(lat, lon, lat + 0.001, lon) == pytest.approx(M_PER_DEG_LAT * 0.001, rel=1e-6)
    east = M_PER_DEG_LAT * 0.001 * math.cos(math.radians(lat))
    assert geo.haversine_m(lat, lon, lat, lon + 0.001) == pytest.approx(east, rel=1e-4)    # ~84.7 m
    assert geo.haversine_m(lat, lon, lat, lon) == 0.0


@pytest.mark.parametrize("e,n,expected", [
    (10, 10, 45), (10, -10, 135), (-10, -10, 225), (-10, 10, 315),     # four quadrants
    (0, 10, 0), (10, 0, 90), (0, -10, 180), (-10, 0, 270),
])
def test_bearings_all_quadrants(e: float, n: float, expected: float) -> None:
    lat, lon = geo.offset_latlon(*BAKU, e, n)
    b = geo.bearing_deg(*BAKU, lat, lon)
    assert abs(geo.wrap180(b - expected)) < 0.05
    assert geo.haversine_m(*BAKU, lat, lon) == pytest.approx(math.hypot(e, n), rel=1e-3)


def test_baku_to_sumgait() -> None:
    # Baku Fountain Square -> Sumgait centre: about 28.5 km, roughly north-west
    d = geo.haversine_m(40.3705, 49.8379, 40.5897, 49.6686)
    b = geo.bearing_deg(40.3705, 49.8379, 40.5897, 49.6686)
    assert 28_000 < d < 29_000
    assert 300 < b < 335


def test_enu_round_trip() -> None:
    for e, n in ((22.0, -10.0), (-3.5, 7.25), (0.0, 0.0), (500.0, 500.0)):
        lat, lon = geo.offset_latlon(*BAKU, e, n)
        e2, n2 = geo.enu_offset(*BAKU, lat, lon)
        assert e2 == pytest.approx(e, abs=1e-3) and n2 == pytest.approx(n, abs=1e-3)


@pytest.mark.parametrize("a,expected", [
    (0, 0), (180, 180), (-180, 180), (181, -179), (-181, 179), (359, -1), (540, 180), (-540, 180), (720.5, 0.5),
])
def test_wrap180(a: float, expected: float) -> None:
    assert geo.wrap180(a) == pytest.approx(expected)


def test_wrap360_and_heading() -> None:
    assert geo.wrap360(-10) == 350 and geo.wrap360(370) == 10
    assert geo.heading_from_enu_angle(0) == 90           # facing east
    assert geo.heading_from_enu_angle(math.pi / 2) == 0  # facing north
    assert geo.heading_from_enu_angle(math.pi) == 270


def test_mean_latlon() -> None:
    assert geo.mean_latlon([]) is None
    assert geo.mean_latlon([(1.0, 2.0), (3.0, 4.0)]) == (2.0, 3.0)
