"""Return-home reference state machine. No Qt.

This is the Python reference for ``firmware/lib/SentinelNav/ReturnHome.cpp``:
same states, same parameters (``settings.RTH_*`` == ``nav_config.h``), same order
of checks. The fake vehicle runs it; the ESP32-S3 will run the C++ copy.

States: idle -> align -> drive -> arrived, plus abort:<reason>.
  1. guidance position = mean of the last RTH_AVG_FIXES fixes; bearing and
     distance to home; error = wrap180(bearing - heading)
  2. align: turn in place (+/- RTH_TURN_CMD) until |err| < RTH_ALIGN_DEG
  3. drive: RTH_DRIVE_CMD +/- RTH_KP * err (clamped); |err| > RTH_REALIGN_DEG -> stop, align
  4. arrived: RTH_ARRIVE_CONSECUTIVE guidance positions in a row inside RTH_ARRIVE_M;
     stop and hold, never move again until a new command
  5. abort (stop and hold): no fix for RTH_FIX_TIMEOUT_S, sats/HDOP outside limits,
     compass invalid, obstacle stop, simulated nav on real firmware
Outputs are left/right commands only; the vehicle's safety layer has the last word.
Mode 0/1 from the laptop cancels at once (``cancel()``).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from sentinel_command import settings
from sentinel_command.core import geo


@dataclass(frozen=True)
class RthInput:
    t: float                                   # seconds (vehicle clock)
    fix_t: float | None                        # time of the newest GPS fix (valid or not)
    fix: tuple[float, float] | None            # newest fix lat/lon, None = no fix
    sats: int
    hdop: float | None
    heading_deg: float | None                  # true heading, None = invalid
    compass_ok: bool                           # present and calibrated
    obstacle: bool                             # sonar / lidar obstacle stop active
    nav_simulated: bool
    home: tuple[float, float] | None


class ReturnHome:
    def __init__(self, allow_simulated: bool = True) -> None:
        """``allow_simulated``: the fake vehicle allows return-home on simulated
        nav; real firmware does not (only with NAV_SIM_ALLOW_RTH, Wokwi)."""
        self.allow_simulated = allow_simulated
        self.state = "idle"
        self.fixes: deque[tuple[float, float]] = deque(maxlen=settings.RTH_AVG_FIXES)
        self.inside = 0
        self.last_fix_t: float | None = None
        self.last_good_t = 0.0
        self.distance_m: float | None = None
        self.bearing_deg: float | None = None
        self.error_deg: float | None = None

    @property
    def active(self) -> bool:
        return self.state in ("align", "drive")

    def start(self, t: float) -> None:
        self.state = "align"
        self.fixes.clear()
        self.inside = 0
        self.last_fix_t = None
        self.last_good_t = t
        self.distance_m = self.bearing_deg = self.error_deg = None

    def cancel(self) -> None:
        self.state = "idle"

    def _abort(self, reason: str) -> tuple[int, int]:
        self.state = f"abort:{reason}"
        return 0, 0

    def update(self, inp: RthInput) -> tuple[int, int]:
        """Called at RTH_UPDATE_HZ. Returns (left, right) in -1000..1000."""
        if not self.active:
            return 0, 0
        if inp.nav_simulated and not self.allow_simulated:
            return self._abort("simulated nav")
        if inp.obstacle:
            return self._abort("obstacle")
        if inp.heading_deg is None or not inp.compass_ok:
            return self._abort("no compass")
        new_fix = inp.fix_t is not None and inp.fix_t != self.last_fix_t
        if new_fix:
            self.last_fix_t = inp.fix_t
            if inp.fix is not None:
                if inp.sats < settings.RTH_MIN_SATS or inp.hdop is None or inp.hdop > settings.RTH_MAX_HDOP:
                    return self._abort("weak fix")
                self.fixes.append(inp.fix)
                self.last_good_t = inp.fix_t  # type: ignore[assignment]
        if inp.t - self.last_good_t > settings.RTH_FIX_TIMEOUT_S:
            return self._abort("no fix")
        if inp.home is None:
            return self._abort("no fix")
        guide = geo.mean_latlon(self.fixes)
        if guide is None:
            return 0, 0                                    # waiting for the first fix
        self.distance_m = geo.haversine_m(*guide, *inp.home)
        self.bearing_deg = geo.bearing_deg(*guide, *inp.home)
        err = geo.wrap180(self.bearing_deg - inp.heading_deg)
        self.error_deg = err
        if new_fix and inp.fix is not None:
            self.inside = self.inside + 1 if self.distance_m <= settings.RTH_ARRIVE_M else 0
            if self.inside >= settings.RTH_ARRIVE_CONSECUTIVE:
                self.state = "arrived"
                return 0, 0
        if self.state == "align":
            if abs(err) >= settings.RTH_ALIGN_DEG:
                turn = settings.RTH_TURN_CMD if err > 0 else -settings.RTH_TURN_CMD
                return turn, -turn                        # err > 0: home is clockwise -> turn right
            self.state = "drive"
        if abs(err) > settings.RTH_REALIGN_DEG:
            self.state = "align"
            return 0, 0
        steer = settings.RTH_KP * err
        left = max(-1000, min(1000, round(settings.RTH_DRIVE_CMD + steer)))
        right = max(-1000, min(1000, round(settings.RTH_DRIVE_CMD - steer)))
        return left, right
