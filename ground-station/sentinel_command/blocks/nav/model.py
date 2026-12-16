"""NavModel: newest sample, fix age, trail, alerts, status line. No Qt.

Alerts (status-strip chips), each reported once per change by ``changes()``:
  SIMULATED NAV (amber, permanent while set) · Nav source lost · GPS not detected ·
  GPS: no fix (after NAV_STARTUP_GRACE_S) · GPS lost (had a fix, none for
  NAV_FIX_LOST_S) · Weak fix · Compass missing · Compass not calibrated ·
  Return home: <state>

Home: from the vehicle (telemetry) for the "vehicle" source, otherwise the
"local home" set in the app (no command is sent for serial / replay).
"""

from __future__ import annotations

import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

from sentinel_command import settings
from sentinel_command.blocks.nav.sources import NavSample
from sentinel_command.core import geo

Clock = Callable[[], float]


@dataclass(frozen=True)
class NavAlert:
    text: str
    level: str = "warn"        # "warn" (amber) | "alert" (red)


def fix_label(sample: NavSample) -> str:
    if not sample.has_fix:
        return "no fix"
    return {1: "3D", 2: "DGPS"}.get(sample.fix, f"q{sample.fix}")


class NavModel:
    def __init__(self, source_kind: str = "vehicle", clock: Clock = time.monotonic) -> None:
        self.source_kind = source_kind       # "vehicle" | "serial" | "replay"
        self.clock = clock
        self.started = clock()
        self.sample: NavSample | None = None
        self.last_fix_t: float | None = None
        self.had_fix = False
        self.trail: deque[tuple[float, float]] = deque(maxlen=settings.NAV_TRAIL_POINTS)
        self.recent_fixes: deque[tuple[float, float]] = deque(maxlen=settings.RTH_AVG_FIXES)
        self.local_home: tuple[float, float] | None = None
        self.source_lost = False
        self.source_error = ""
        self._reported: dict[str, NavAlert] = {}

    def reset(self, source_kind: str) -> None:
        """New source: forget everything but the local home."""
        home = self.local_home
        self.__init__(source_kind, self.clock)  # type: ignore[misc]
        self.local_home = home

    # --- input -----------------------------------------------------------------------------
    def update(self, s: NavSample) -> None:
        self.sample = s
        self.source_lost = False
        if s.has_fix:
            pos = (s.lat, s.lon)
            if not self.trail or self.trail[-1] != pos:
                self.trail.append(pos)                     # type: ignore[arg-type]
                self.recent_fixes.append(pos)              # type: ignore[arg-type]
            self.last_fix_t = s.t
            self.had_fix = True

    def set_lost(self, error: str) -> None:
        self.source_lost, self.source_error = True, error

    # --- derived ----------------------------------------------------------------------------
    @property
    def vehicle_source(self) -> bool:
        return self.source_kind == "vehicle"

    @property
    def home(self) -> tuple[float, float] | None:
        if self.vehicle_source:
            return self.sample.home if self.sample else None
        if self.source_kind == "replay" and self.sample is not None and self.sample.home is not None:
            return self.sample.home                     # the home recorded with the run
        return self.local_home

    @property
    def home_label(self) -> str:
        if self.vehicle_source:
            return "home"
        if self.source_kind == "replay" and self.sample is not None and self.sample.home is not None:
            return "recorded home"
        return "local home"

    def fix_ok(self, now: float | None = None) -> bool:
        now = self.clock() if now is None else now
        return (self.sample is not None and self.sample.has_fix and self.last_fix_t is not None
                and now - self.last_fix_t < settings.NAV_FIX_LOST_S)

    def weak(self) -> bool:
        s = self.sample
        return s is not None and s.has_fix and (
            s.sats < settings.NAV_WEAK_SATS or s.hdop is None or s.hdop > settings.NAV_WEAK_HDOP)

    def accuracy_m(self) -> float | None:
        s = self.sample
        if s is None or not s.has_fix:
            return None
        hdop = s.hdop if s.hdop is not None else 1.0
        return max(settings.NAV_ACCURACY_MIN_M, settings.NAV_ACCURACY_MIN_M * hdop)

    def position(self) -> tuple[float, float] | None:
        s = self.sample
        return (s.lat, s.lon) if s is not None and s.has_fix else None  # type: ignore[return-value]

    def home_vector(self) -> tuple[float, float] | None:
        """(distance m, bearing deg) from the robot to home."""
        pos, home = self.position(), self.home
        if pos is None or home is None:
            return None
        return geo.haversine_m(*pos, *home), geo.bearing_deg(*pos, *home)

    def averaged_fix(self) -> tuple[float, float] | None:
        """Mean of the last RTH_AVG_FIXES fixes (for the local home)."""
        return geo.mean_latlon(self.recent_fixes)

    def rth_ready(self, now: float | None = None) -> tuple[bool, str]:
        """May the operator press Return home? (reason when not)"""
        s = self.sample
        if not self.vehicle_source:
            return False, "return home needs the vehicle source"
        if s is None:
            return False, "no nav data"
        if not self.fix_ok(now):
            return False, "no fix"
        if s.sats < settings.RTH_MIN_SATS:
            return False, f"only {s.sats} satellites"
        if s.hdop is None or s.hdop > settings.RTH_MAX_HDOP:
            return False, "HDOP too high"
        if not s.compass_present or s.heading_deg is None:
            return False, "compass missing"
        if not s.compass_calibrated:
            return False, "compass not calibrated"
        if self.home is None:
            return False, "no home set"
        return True, ""

    # --- alerts --------------------------------------------------------------------------------
    def alerts(self, now: float | None = None) -> list[NavAlert]:
        now = self.clock() if now is None else now
        s = self.sample
        out: list[NavAlert] = []
        if s is not None and s.simulated:
            out.append(NavAlert("SIMULATED NAV", "warn"))
        if self.source_lost:
            out.append(NavAlert("Nav source lost", "alert"))
        if s is None:
            return out
        if not s.gps_present:
            out.append(NavAlert("GPS not detected", "alert"))
        elif self.had_fix and not self.fix_ok(now):
            out.append(NavAlert("GPS lost", "alert"))
        elif not self.had_fix and now - self.started >= settings.NAV_STARTUP_GRACE_S:
            out.append(NavAlert("GPS: no fix", "warn"))
        elif self.fix_ok(now) and self.weak():
            out.append(NavAlert("Weak fix", "warn"))
        if not s.compass_present:
            out.append(NavAlert("Compass missing", "alert"))
        elif not s.compass_calibrated:
            out.append(NavAlert("Compass not calibrated", "warn"))
        if self.vehicle_source and s.rth_state != "idle":
            level = "alert" if s.rth_state.startswith("abort") else "warn"
            out.append(NavAlert(f"Return home: {s.rth_state}", level))
        return out

    def changes(self, now: float | None = None) -> tuple[list[NavAlert], list[NavAlert]]:
        """(raised, cleared) since the last call: log each change exactly once."""
        current = {a.text: a for a in self.alerts(now)}
        raised = [a for k, a in current.items() if k not in self._reported]
        cleared = [a for k, a in self._reported.items() if k not in current]
        self._reported = current
        return raised, cleared

    # --- status line ------------------------------------------------------------------------------
    def status_line(self, now: float | None = None) -> str:
        """e.g. "fix 3D · 8 sats · HDOP 1.2 · 2.5 m · hdg 87° · home 12.4 m @ 214°"."""
        s = self.sample
        if s is None:
            return "no nav data"
        parts = [f"fix {fix_label(s)}", f"{s.sats} sats"]
        if s.hdop is not None:
            parts.append(f"HDOP {s.hdop:.1f}")
        acc = self.accuracy_m()
        if acc is not None:
            parts.append(f"{acc:.1f} m")
        parts.append("hdg --" if s.heading_deg is None else f"hdg {s.heading_deg:.0f}°")
        hv = self.home_vector()
        if hv is not None:
            parts.append(f"{self.home_label} {hv[0]:.1f} m @ {hv[1]:.0f}°")
        elif self.home is None:
            parts.append(f"no {self.home_label}")
        return " · ".join(parts)
