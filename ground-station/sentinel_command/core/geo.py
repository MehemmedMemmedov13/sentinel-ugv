"""Small geodesy helpers: distance, bearing, local ENU offsets, angle wrap. No Qt.

Bearings and headings are degrees clockwise from true north (0..360).
ENU = metres East, North of a reference point (flat-earth, fine for < 10 km).
The firmware (``firmware/lib/SentinelNav/ReturnHome.cpp``) uses the same formulas.
"""

from __future__ import annotations

import math
from collections.abc import Iterable

EARTH_R_M = 6_371_008.8          # mean Earth radius (IUGG)


def wrap180(deg: float) -> float:
    """Angle to (-180, 180]."""
    d = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if d == -180.0 else d


def wrap360(deg: float) -> float:
    """Angle to [0, 360)."""
    return deg % 360.0


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in metres."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R_M * math.asin(min(1.0, math.sqrt(a)))


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Initial bearing from point 1 to point 2, degrees clockwise from north, [0, 360)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return wrap360(math.degrees(math.atan2(y, x)))


def enu_offset(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
    """(east, north) metres of (lat, lon) from the reference (lat0, lon0)."""
    north = math.radians(lat - lat0) * EARTH_R_M
    east = math.radians(lon - lon0) * EARTH_R_M * math.cos(math.radians((lat + lat0) / 2))
    return east, north


def offset_latlon(lat0: float, lon0: float, east: float, north: float) -> tuple[float, float]:
    """The point ``east``, ``north`` metres from (lat0, lon0)."""
    lat = lat0 + math.degrees(north / EARTH_R_M)
    lon = lon0 + math.degrees(east / (EARTH_R_M * math.cos(math.radians((lat + lat0) / 2))))
    return lat, lon


def mean_latlon(points: Iterable[tuple[float, float]]) -> tuple[float, float] | None:
    """Plain mean of nearby fixes (fine for points metres apart)."""
    pts = list(points)
    if not pts:
        return None
    return sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)


def heading_from_enu_angle(rad_ccw_from_east: float) -> float:
    """Math angle (radians, CCW from east) -> compass heading (degrees CW from north)."""
    return wrap360(90.0 - math.degrees(rad_ccw_from_east))
