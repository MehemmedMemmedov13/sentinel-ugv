"""VehicleState (one snapshot) and StateStore (thread-safe latest snapshot).

Extension point: a new sensor adds its fields to ``VehicleState`` and copies
them in ``StateStore.update_telemetry`` (plus ``protocol.py``); nothing else.
"""

from __future__ import annotations

import copy
import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field

from sentinel_command import settings
from sentinel_command.core import protocol as p


@dataclass
class VehicleState:
    # --- telemetry (raw ICD units) ---
    seq: int = 0
    mode: int = p.Mode.STOP
    battery_mv: int = 0
    sonar_left_mm: int = 0
    sonar_right_mm: int = 0
    lidar_mm: int = 0
    radar: list[p.RadarTarget] = field(default_factory=list)
    lat_e7: int = 0
    lon_e7: int = 0
    fix: int = 0
    sats: int = 0
    heading_cdeg: int = p.HEADING_INVALID
    door_state: int = p.DoorState.UNKNOWN
    fault_flags: int = 0
    hdop_x10: int = p.HDOP_UNKNOWN
    nav_flags: int = 0
    home_lat_e7: int = 0
    home_lon_e7: int = 0
    rth_state: int = 0
    # --- link ---
    has_telemetry: bool = False
    link_ok: bool = False
    link_age_s: float = math.inf
    tx_count: int = 0
    rx_count: int = 0
    bad_count: int = 0

    @property
    def battery_v(self) -> float:
        return self.battery_mv / 1000

    @property
    def heading_deg(self) -> float | None:
        """True heading in degrees, or None when the vehicle reports it invalid."""
        return None if self.heading_cdeg == p.HEADING_INVALID else self.heading_cdeg / 100

    @property
    def hdop(self) -> float | None:
        return None if self.hdop_x10 == p.HDOP_UNKNOWN else self.hdop_x10 / 10

    @property
    def home(self) -> tuple[float, float] | None:
        if not self.nav_flags & p.NAV_HOME_SET:
            return None
        return self.home_lat_e7 / 1e7, self.home_lon_e7 / 1e7

    @property
    def rth_name(self) -> str:
        return p.rth_name(self.rth_state)

    def has_fault(self, bit: int) -> bool:
        return bool(self.fault_flags & bit)


class StateStore:
    """Written by the link threads, read by the UI at UI rate."""

    def __init__(self, link_timeout_s: float = settings.LINK_TIMEOUT_S,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._lock = threading.Lock()
        self._state = VehicleState()
        self._last_rx = -math.inf
        self._timeout = link_timeout_s
        self._clock = clock

    def update_telemetry(self, pkt: p.TelemetryPacket, now: float | None = None) -> None:
        with self._lock:
            s = self._state
            s.seq, s.mode, s.battery_mv = pkt.seq, pkt.mode, pkt.battery_mv
            s.sonar_left_mm, s.sonar_right_mm, s.lidar_mm = pkt.sonar_left_mm, pkt.sonar_right_mm, pkt.lidar_mm
            s.radar = [copy.copy(t) for t in pkt.radar]
            s.lat_e7, s.lon_e7, s.fix, s.sats = pkt.lat_e7, pkt.lon_e7, pkt.fix, pkt.sats
            s.heading_cdeg, s.door_state, s.fault_flags = pkt.heading_cdeg, pkt.door_state, pkt.fault_flags
            s.hdop_x10, s.nav_flags, s.rth_state = pkt.hdop_x10, pkt.nav_flags, pkt.rth_state
            s.home_lat_e7, s.home_lon_e7 = pkt.home_lat_e7, pkt.home_lon_e7
            s.has_telemetry = True
            s.rx_count += 1
            self._last_rx = self._clock() if now is None else now

    def count_tx(self) -> None:
        with self._lock:
            self._state.tx_count += 1

    def count_bad(self) -> None:
        with self._lock:
            self._state.bad_count += 1

    def link_ok(self, now: float | None = None) -> bool:
        now = self._clock() if now is None else now
        with self._lock:
            return now - self._last_rx < self._timeout

    def snapshot(self, now: float | None = None) -> VehicleState:
        """A deep copy with link age / link OK computed for ``now``."""
        now = self._clock() if now is None else now
        with self._lock:
            s = copy.deepcopy(self._state)
            last = self._last_rx
        s.link_age_s = now - last
        s.link_ok = s.link_age_s < self._timeout
        return s
