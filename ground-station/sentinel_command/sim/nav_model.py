"""GPS + compass error models and skid-steer kinematics for the fake vehicle. No Qt.

Frames: local ENU metres (east, north) from the simulator's reference point
(``SIM_HOME``); yaw in radians CCW from east; compass heading in degrees CW
from true north.

GPS model (NEO-6M-like, first-pass estimates from settings.SIM_GPS_*):
  * per-axis Gauss-Markov wander, sigma = CEP / 1.1774, time constant tau,
    plus white noise: a parked robot's dot drifts slowly, like a real receiver
  * sats random-walk 6..10, HDOP random-walk 0.9..2.0
  * cold start: no fix for ``cold_start_s``, then 3x the error settling over ``settle_s``
  * optional dropout window and "not present"
Compass model: true heading + bias + noise + motor interference x |mean motor cmd| / 1000.

The C++ ``SimNav`` (firmware, -DNAV_SIM) is a simplified copy of this file.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from sentinel_command import settings

SIGMA_PER_CEP = 1 / 1.1774        # 2-D Rayleigh: CEP = 1.1774 sigma


# --- kinematics ---------------------------------------------------------------------

def skid_steer(left_cmd: float, right_cmd: float, max_speed: float = settings.SIM_MAX_SPEED_MPS,
               track_m: float = settings.SIM_TRACK_M,
               skid: float = settings.SIM_SKID_FACTOR) -> tuple[float, float]:
    """Commands -1000..1000 -> (v m/s forward, omega rad/s CCW)."""
    vl = max(-1.0, min(1.0, left_cmd / 1000)) * max_speed
    vr = max(-1.0, min(1.0, right_cmd / 1000)) * max_speed
    return (vl + vr) / 2, (vr - vl) / (track_m * skid)


@dataclass
class Pose:
    e: float = 0.0
    n: float = 0.0
    yaw: float = math.pi / 2        # rad CCW from east (pi/2 = facing north)

    @property
    def heading_deg(self) -> float:
        """Compass-style true heading of this pose."""
        return (90.0 - math.degrees(self.yaw)) % 360.0


def integrate(pose: Pose, v: float, omega: float, dt: float) -> Pose:
    """Midpoint integration of a unicycle model."""
    mid = pose.yaw + omega * dt / 2
    yaw = pose.yaw + omega * dt
    yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
    return Pose(pose.e + v * math.cos(mid) * dt, pose.n + v * math.sin(mid) * dt, yaw)


# --- GPS --------------------------------------------------------------------------------

@dataclass(frozen=True)
class GpsFix:
    t: float
    e: float | None           # measured position, ENU metres; None = no fix
    n: float | None
    quality: int              # 0 none, 1 GPS
    sats: int
    hdop: float | None

    @property
    def valid(self) -> bool:
        return self.quality > 0 and self.e is not None


class GpsModel:
    def __init__(self, rng: random.Random, *, hz: float = settings.SIM_GPS_HZ,
                 cep_m: float = settings.SIM_GPS_CEP_M, tau_s: float = settings.SIM_GPS_TAU_S,
                 white_m: float = settings.SIM_GPS_WHITE_M,
                 cold_start_s: float = settings.SIM_GPS_COLD_START_S,
                 settle_s: float = settings.SIM_GPS_SETTLE_S,
                 present: bool = True, drop_at: float | None = None, drop_for: float = 0.0) -> None:
        self.rng = rng
        self.period = 1.0 / hz
        self.sigma = cep_m * SIGMA_PER_CEP
        self.tau = tau_s
        self.white = white_m
        self.cold_start = cold_start_s
        self.settle = settle_s
        self.present = present
        self.drop_at, self.drop_for = drop_at, drop_for
        self.t0: float | None = None
        self.next_t = 0.0
        self.gm = [rng.gauss(0, self.sigma), rng.gauss(0, self.sigma)]
        self.sats = 8
        self.hdop = 1.2
        self.last: GpsFix | None = None
        self._last_gm_t: float | None = None

    def in_dropout(self, t: float) -> bool:
        if self.t0 is None or self.drop_at is None:
            return False
        el = t - self.t0
        return self.drop_at <= el < self.drop_at + self.drop_for

    def _step_gm(self, t: float) -> None:
        dt = 0.0 if self._last_gm_t is None else t - self._last_gm_t
        self._last_gm_t = t
        if dt <= 0:
            return
        a = math.exp(-dt / self.tau)
        s = self.sigma * math.sqrt(max(0.0, 1 - a * a))
        self.gm = [x * a + self.rng.gauss(0, s) for x in self.gm]

    def _walk(self) -> None:
        if self.rng.random() < 0.15:
            self.sats = min(10, max(6, self.sats + self.rng.choice((-1, 1))))
        self.hdop = min(2.0, max(0.9, self.hdop + self.rng.gauss(0, 0.05)))

    def update(self, t: float, true_e: float, true_n: float) -> GpsFix | None:
        """Call often; returns a new ``GpsFix`` at the GPS rate, else None.
        ``self.last`` always holds the newest fix (valid or not)."""
        if self.t0 is None:
            self.t0, self.next_t = t, t
        if t < self.next_t:
            return None
        self.next_t += self.period
        if self.next_t <= t:
            self.next_t = t + self.period
        if not self.present:
            self.last = None
            return None
        self._step_gm(t)
        self._walk()
        el = t - self.t0
        if el < self.cold_start or self.in_dropout(t):
            fix = GpsFix(t, None, None, 0, self.rng.randint(0, 3), None)
        else:
            since = el - self.cold_start
            scale = 3.0 - 2.0 * min(1.0, since / self.settle) if self.cold_start > 0 else 1.0
            ex = scale * self.gm[0] + self.rng.gauss(0, self.white)
            ey = scale * self.gm[1] + self.rng.gauss(0, self.white)
            fix = GpsFix(t, true_e + ex, true_n + ey, 1, self.sats, round(self.hdop, 1))
        self.last = fix
        return fix


# --- compass ------------------------------------------------------------------------------

class CompassModel:
    def __init__(self, rng: random.Random, *, present: bool = True, calibrated: bool = True,
                 noise_deg: float = settings.SIM_COMPASS_NOISE_DEG,
                 bias_deg: float = settings.SIM_COMPASS_BIAS_DEG,
                 uncal_bias_deg: float = settings.SIM_COMPASS_UNCAL_BIAS_DEG,
                 interference_deg: float = settings.SIM_MOTOR_INTERFERENCE_DEG) -> None:
        self.rng = rng
        self.present, self.calibrated = present, calibrated
        self.noise = noise_deg
        self.bias = bias_deg if calibrated else uncal_bias_deg
        self.interference = interference_deg

    def heading(self, true_heading_deg: float, mean_abs_cmd: float = 0.0) -> float | None:
        """Measured true heading in degrees [0, 360), or None when not present."""
        if not self.present:
            return None
        motor = self.interference * min(1.0, abs(mean_abs_cmd) / 1000)
        return (true_heading_deg + self.bias + motor + self.rng.gauss(0, self.noise)) % 360.0
