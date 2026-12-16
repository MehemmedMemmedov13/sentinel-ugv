"""Fake Sentinel vehicle: kinematics, failsafe, door, battery, GPS, compass,
return-home, in a virtual room or an open field.

``FakeVehicle`` is pure logic with an injected clock (``now`` arguments) so it
is testable without sockets. ``SimServer`` wraps it in a UDP loop that speaks
the ICD exactly like the real ESP32-S3 will.

World frame: x = east, y = north (metres); heading 0 = east, CCW. The world
point ``origin`` corresponds to the GPS reference ``nav.home_ref`` (SIM_HOME).
Nav data is always flagged ``nav_simulated``.
"""

from __future__ import annotations

import math
import random
import select
import socket
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass

from sentinel_command import settings
from sentinel_command.core import geo
from sentinel_command.core import protocol as p
from sentinel_command.sim.nav_model import CompassModel, GpsModel, skid_steer
from sentinel_command.sim.return_home import ReturnHome, RthInput

TOP_SPEED_MPS = settings.SIM_MAX_SPEED_MPS
TRACK_M = settings.SIM_TRACK_M
EFFECTIVE_TRACK_M = settings.SIM_TRACK_M * settings.SIM_SKID_FACTOR
BODY_RADIUS_M = 0.12
SONAR_CONE_DEG = 15.0
SONAR_MAX_M = 1.5
SONAR_OFFSET_M = (0.10, 0.06)      # forward, lateral offset of each sonar
OBSTACLE_MM = 150
SPEED_LIMIT_FRACTION = 0.30
DOOR_TIME_S = 1.5
IDLE_DRAIN_VPS = 0.001             # V/s idle
DRIVE_DRAIN_VPS = 0.004            # extra V/s at full throttle
LOAD_SAG_V = 0.3                   # voltage sag at full throttle

# sensors the fake vehicle does not simulate (GPS/compass bits come from nav_flags)
MISSING_SENSORS = p.FAULT_RADAR_MISSING | p.FAULT_LIDAR_MISSING | p.FAULT_CAMERA_MISSING

Segment = tuple[float, float, float, float]


@dataclass
class Room:
    """6 x 3.2 m room with one box obstacle. Origin at the bottom-left corner."""

    width: float = 6.0
    height: float = 3.2
    box: tuple[float, float, float, float] = (4.0, 1.2, 4.6, 2.0)  # x0, y0, x1, y1

    def segments(self) -> list[Segment]:
        w, h = self.width, self.height
        x0, y0, x1, y1 = self.box
        return [
            (0, 0, w, 0), (w, 0, w, h), (w, h, 0, h), (0, h, 0, 0),
            (x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0),
        ]

    def collides(self, x: float, y: float, r: float) -> bool:
        if x < r or y < r or x > self.width - r or y > self.height - r:
            return True
        x0, y0, x1, y1 = self.box
        cx, cy = min(max(x, x0), x1), min(max(y, y0), y1)
        return (x - cx) ** 2 + (y - cy) ** 2 < r * r


class OpenField:
    """No walls: for outdoor nav tests (sonars see nothing, capped at 1.5 m)."""

    def segments(self) -> list[Segment]:
        return []

    def collides(self, x: float, y: float, r: float) -> bool:
        return False


@dataclass
class SimNavConfig:
    """Fake-vehicle nav options (CLI flags of python -m sentinel_command.sim)."""

    home_ref: tuple[float, float] = settings.SIM_HOME   # lat/lon of the world origin
    start_offset: tuple[float, float] | None = None     # E,N metres from home; open field, home preset
    gps_hz: float = settings.SIM_GPS_HZ
    gps_cep_m: float = settings.SIM_GPS_CEP_M
    cold_start_s: float = settings.SIM_GPS_COLD_START_S
    gps_drop_at: float | None = None
    gps_drop_for: float = 0.0
    no_gps: bool = False
    no_compass: bool = False
    uncalibrated: bool = False
    seed: int | None = None


def _ray_hit(ox: float, oy: float, dx: float, dy: float, seg: Segment) -> float | None:
    x1, y1, x2, y2 = seg
    ex, ey = x2 - x1, y2 - y1
    den = dx * ey - dy * ex
    if abs(den) < 1e-12:
        return None
    t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
    u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
    return t if t >= 0 and 0 <= u <= 1 else None


class FakeVehicle:
    def __init__(self, battery_v: float = 8.2, room: Room | OpenField | None = None,
                 x: float = 1.0, y: float = 1.6, heading: float = 0.0, now: float = 0.0,
                 nav: SimNavConfig | None = None) -> None:
        self.nav = nav or SimNavConfig()
        self.home: tuple[float, float] | None
        if self.nav.start_offset is not None:          # outdoor: start E,N from a preset home
            room = room or OpenField()
            x, y = self.nav.start_offset
            self.origin = (0.0, 0.0)
            self.home = self.nav.home_ref
        else:                                         # room: GPS reference = start point
            self.origin = (x, y)
            self.home = None                          # first good fix becomes home
        self.room = room or Room()
        self.x, self.y, self.heading = x, y, heading   # heading rad, 0 = +x (east), CCW
        rng = random.Random(self.nav.seed)
        self.gps = GpsModel(rng, hz=self.nav.gps_hz, cep_m=self.nav.gps_cep_m,
                            cold_start_s=self.nav.cold_start_s, present=not self.nav.no_gps,
                            drop_at=self.nav.gps_drop_at, drop_for=self.nav.gps_drop_for)
        self.compass = CompassModel(rng, present=not self.nav.no_compass,
                                    calibrated=not self.nav.uncalibrated)
        self.fixes: deque[tuple[float, float]] = deque(maxlen=settings.RTH_AVG_FIXES)
        self.rth = ReturnHome(allow_simulated=True)   # fake vehicle allows it (real firmware refuses)
        self.rth_cmd = (0, 0)
        self._next_rth = now
        self.compass_deg: float | None = None
        self.failsafe_s = settings.VEHICLE_FAILSAFE_S   # vehicle-clock seconds (see SimServer.time_scale)
        self.battery_rest_v = battery_v
        self.battery_v = battery_v
        self.mode = p.Mode.STOP
        self.cmd_left = 0
        self.cmd_right = 0
        self.door_pos = 0.0          # 0 closed .. 1 open
        self.door_dir = 0            # +1 opening, -1 closing, 0 still
        self.low_latched = battery_v < settings.LOW_BATTERY_V
        self.critical_latched = battery_v < settings.CRITICAL_BATTERY_V
        self.last_control = -math.inf
        self.last_step = now
        self.in_control = False
        self.seq = 0
        self.wheel_left = 0.0        # m/s actually applied
        self.wheel_right = 0.0
        self.obstacle = False
        self.speed_limited = False
        self.sonar_mm = (0, 0)
        self._update_sonars()

    # --- inputs ---------------------------------------------------------------
    def on_control(self, pkt: p.ControlPacket, now: float) -> None:
        self.last_control = now
        prev = self.mode
        self.mode = p.Mode(pkt.mode) if pkt.mode in (0, 1, 2) else p.Mode.STOP
        if self.mode == p.Mode.RETURN_HOME and prev != p.Mode.RETURN_HOME:
            self.rth.start(now)                       # only on command (mode 2)
            self._next_rth = now
        elif self.mode != p.Mode.RETURN_HOME and self.rth.state != "idle":
            self.rth.cancel()                         # mode 0/1 cancels at once
            self.rth_cmd = (0, 0)
        self.cmd_left, self.cmd_right = pkt.left, pkt.right
        if pkt.flags & p.FLAG_TAKE_CONTROL:
            self.in_control = True
        if pkt.flags & p.FLAG_SET_HOME and self.fixes:
            self.home = geo.mean_latlon(self.fixes)       # mean of the last RTH_AVG_FIXES fixes
        if pkt.door == p.DoorCmd.OPEN and self.door_pos < 1.0:
            self.door_dir = 1
        elif pkt.door == p.DoorCmd.CLOSE and self.door_pos > 0.0:
            self.door_dir = -1

    # --- derived state --------------------------------------------------------
    def link_timed_out(self, now: float) -> bool:
        return now - self.last_control > self.failsafe_s

    @property
    def door_state(self) -> p.DoorState:
        if self.door_dir > 0:
            return p.DoorState.OPENING
        if self.door_dir < 0:
            return p.DoorState.CLOSING
        return p.DoorState.OPEN if self.door_pos >= 1.0 else p.DoorState.CLOSED

    def speed(self) -> float:
        return (self.wheel_left + self.wheel_right) / 2

    # --- simulation -------------------------------------------------------------
    def step(self, now: float) -> None:
        dt = max(0.0, now - self.last_step)
        self.last_step = now
        self._step_door(dt)
        self._update_sonars()
        self._step_nav(now)
        self._step_drive(now, dt)
        self._step_battery(dt)

    # --- nav --------------------------------------------------------------------------
    def true_enu(self) -> tuple[float, float]:
        return self.x - self.origin[0], self.y - self.origin[1]

    def true_heading_deg(self) -> float:
        return geo.heading_from_enu_angle(self.heading)

    def fix_latlon(self) -> tuple[float, float] | None:
        f = self.gps.last
        if f is None or not f.valid:
            return None
        return geo.offset_latlon(*self.nav.home_ref, f.e, f.n)

    def nav_flags(self) -> int:
        flags = p.NAV_SIMULATED
        if self.gps.present:
            flags |= p.NAV_GPS_PRESENT
        if self.compass.present:
            flags |= p.NAV_COMPASS_PRESENT
            if self.compass.calibrated:
                flags |= p.NAV_COMPASS_CALIBRATED
        if self.home is not None:
            flags |= p.NAV_HOME_SET
        return flags

    def _step_nav(self, now: float) -> None:
        e, n = self.true_enu()
        fix = self.gps.update(now, e, n)
        if fix is not None and fix.valid:
            ll = geo.offset_latlon(*self.nav.home_ref, fix.e, fix.n)
            self.fixes.append(ll)
            good = fix.sats >= settings.RTH_MIN_SATS and (fix.hdop or 99.0) <= settings.RTH_MAX_HDOP
            if self.home is None and good:
                self.home = ll                         # first good fix becomes home
        mean_cmd = (abs(self.wheel_left) + abs(self.wheel_right)) / (2 * TOP_SPEED_MPS) * 1000
        self.compass_deg = self.compass.heading(self.true_heading_deg(), mean_cmd)
        if self.link_timed_out(now) and self.rth.active:
            self.rth.cancel()                          # lost link: stop and hold (ICD section 8)
        if self.rth.active and now >= self._next_rth:
            self._next_rth = now + 1 / settings.RTH_UPDATE_HZ
            f = self.gps.last
            self.rth_cmd = self.rth.update(RthInput(
                t=now, fix_t=f.t if f else None, fix=self.fix_latlon(), sats=f.sats if f else 0,
                hdop=f.hdop if f else None, heading_deg=self.compass_deg,
                compass_ok=self.compass.present and self.compass.calibrated,
                obstacle=self.obstacle, nav_simulated=True, home=self.home))
        if not self.rth.active:
            self.rth_cmd = (0, 0)

    def _step_door(self, dt: float) -> None:
        if self.door_dir:
            self.door_pos = min(1.0, max(0.0, self.door_pos + self.door_dir * dt / DOOR_TIME_S))
            # stop only at the end we are moving towards (dt can be 0 on coarse clocks)
            if (self.door_dir > 0 and self.door_pos >= 1.0) or (self.door_dir < 0 and self.door_pos <= 0.0):
                self.door_dir = 0

    def _step_drive(self, now: float, dt: float) -> None:
        left, right = self.cmd_left / 1000, self.cmd_right / 1000
        if self.mode == p.Mode.RETURN_HOME:
            left, right = self.rth_cmd[0] / 1000, self.rth_cmd[1] / 1000
        elif self.mode != p.Mode.MANUAL:
            left = right = 0.0
        if self.link_timed_out(now) or self.critical_latched:
            left = right = 0.0
        reversing = (left + right) / 2 < 0
        self.speed_limited = reversing or self.door_state != p.DoorState.CLOSED
        if self.speed_limited:
            lim = SPEED_LIMIT_FRACTION
            left, right = max(-lim, min(lim, left)), max(-lim, min(lim, right))
        v, w = skid_steer(left * 1000, right * 1000)
        self.obstacle = any(0 < d < OBSTACLE_MM for d in self.sonar_mm)
        if self.obstacle and v > 0:
            v = 0.0
        self.wheel_left = v - w * EFFECTIVE_TRACK_M / 2
        self.wheel_right = v + w * EFFECTIVE_TRACK_M / 2
        heading = self.heading + w * dt
        nx = self.x + v * math.cos(heading) * dt
        ny = self.y + v * math.sin(heading) * dt
        self.heading = (heading + math.pi) % (2 * math.pi) - math.pi
        if not self.room.collides(nx, ny, BODY_RADIUS_M):
            self.x, self.y = nx, ny
        else:
            self.wheel_left = self.wheel_right = 0.0

    def _step_battery(self, dt: float) -> None:
        throttle = min(1.0, (abs(self.wheel_left) + abs(self.wheel_right)) / (2 * TOP_SPEED_MPS))
        self.battery_rest_v -= (IDLE_DRAIN_VPS + DRIVE_DRAIN_VPS * throttle) * dt
        self.battery_v = self.battery_rest_v - LOAD_SAG_V * throttle
        if self.battery_v < settings.LOW_BATTERY_V:
            self.low_latched = True
        if self.battery_v < settings.CRITICAL_BATTERY_V:
            self.critical_latched = True

    def _sonar(self, side: int) -> int:
        fwd, lat = SONAR_OFFSET_M
        c, s = math.cos(self.heading), math.sin(self.heading)
        ox = self.x + fwd * c - side * lat * s
        oy = self.y + fwd * s + side * lat * c
        best = SONAR_MAX_M
        half = math.radians(SONAR_CONE_DEG / 2)
        for i in range(7):
            a = self.heading - half + i * (2 * half / 6)
            dx, dy = math.cos(a), math.sin(a)
            for seg in self.room.segments():
                t = _ray_hit(ox, oy, dx, dy, seg)
                if t is not None and t < best:
                    best = t
        return int(round(best * 1000))

    def _update_sonars(self) -> None:
        self.sonar_mm = (self._sonar(+1), self._sonar(-1))

    # --- output -------------------------------------------------------------------
    def fault_flags(self, now: float) -> int:
        f = p.with_nav_faults(MISSING_SENSORS, self.nav_flags())
        if self.link_timed_out(now):
            f |= p.FAULT_LINK_TIMEOUT
        if self.low_latched:
            f |= p.FAULT_LOW_BATTERY
        if self.critical_latched:
            f |= p.FAULT_CRITICAL_BATTERY
        if self.obstacle:
            f |= p.FAULT_OBSTACLE
        if self.speed_limited:
            f |= p.FAULT_SPEED_LIMITED
        return f

    def telemetry(self, now: float) -> p.TelemetryPacket:
        self.seq = (self.seq + 1) & 0xFFFF
        f = self.gps.last
        ll = self.fix_latlon()
        hdg = self.compass_deg
        return p.TelemetryPacket(
            seq=self.seq,
            mode=self.mode,
            battery_mv=max(0, int(round(self.battery_v * 1000))),
            sonar_left_mm=self.sonar_mm[0],
            sonar_right_mm=self.sonar_mm[1],
            lat_e7=round(ll[0] * 1e7) if ll else 0,
            lon_e7=round(ll[1] * 1e7) if ll else 0,
            fix=f.quality if f else 0,
            sats=f.sats if f else 0,
            heading_cdeg=p.HEADING_INVALID if hdg is None else int(round(hdg * 100)) % 36000,
            door_state=self.door_state,
            fault_flags=self.fault_flags(now),
            hdop_x10=p.HDOP_UNKNOWN if f is None or f.hdop is None else min(254, int(round(f.hdop * 10))),
            nav_flags=self.nav_flags(),
            home_lat_e7=round(self.home[0] * 1e7) if self.home else 0,
            home_lon_e7=round(self.home[1] * 1e7) if self.home else 0,
            rth_state=p.RTH_CODES.get(self.rth.state, 0),
        )  # lidar, radar: 0 (not fitted)

    def home_distance(self) -> float | None:
        """True distance to home in metres (status line and tests)."""
        if self.home is None:
            return None
        he, hn = geo.enu_offset(*self.nav.home_ref, *self.home)
        e, n = self.true_enu()
        return math.hypot(e - he, n - hn)

    def status_line(self, now: float) -> str:
        faults = ", ".join(n for n in p.fault_names(self.fault_flags(now) & ~MISSING_SENSORS)) or "-"
        f = self.gps.last
        gps = (f"gps {f.sats} sats" if f and f.valid else "gps no fix") if self.gps.present else "gps OFF"
        hd = self.home_distance()
        home = "-" if hd is None else f"{hd:.1f} m"
        return (f"pos=({self.x:6.2f},{self.y:6.2f}) m hdg={self.true_heading_deg():5.1f} "
                f"v={self.speed():+.2f} m/s mode={self.mode.name:<11} "
                f"door={self.door_state.name:<7} batt={self.battery_v:.2f} V "
                f"sonar={self.sonar_mm[0]}/{self.sonar_mm[1]} mm | {gps} home {home} rth={self.rth.state}"
                f" | faults={faults}")


def _no_connreset(sock: socket.socket) -> None:
    """Windows: stop ICMP 'port unreachable' from killing recvfrom()."""
    if sys.platform == "win32" and hasattr(socket, "SIO_UDP_CONNRESET"):
        sock.ioctl(socket.SIO_UDP_CONNRESET, False)  # type: ignore[attr-defined]


class SimServer:
    """UDP wrapper: control in on ``control_port``, telemetry out to the last
    valid sender's IP on ``telemetry_port``. Simulates loss and one-way latency."""

    def __init__(self, vehicle: FakeVehicle | None = None, *, host: str = "0.0.0.0",
                 control_port: int = settings.CONTROL_PORT,
                 telemetry_port: int = settings.TELEMETRY_PORT,
                 loss: float = 0.0, latency_ms: float = 0.0, verbose: bool = False,
                 seed: int | None = None, time_scale: float = 1.0) -> None:
        """``time_scale`` > 1 runs the vehicle's clock faster than real time (tests only)."""
        self.vehicle = vehicle or FakeVehicle(now=time.monotonic())
        self.time_scale = time_scale
        self._t0 = time.monotonic()
        # the 400 ms failsafe stays 400 ms of *real* time when the vehicle clock is scaled
        self.vehicle.failsafe_s = settings.VEHICLE_FAILSAFE_S * time_scale
        self.telemetry_port = telemetry_port
        self.loss = loss
        self.latency = latency_ms / 1000
        self.verbose = verbose
        self.rng = random.Random(seed)
        self.lock = threading.Lock()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _no_connreset(self.sock)
        self.sock.bind((host, control_port))
        self.sock.setblocking(False)
        self.control_port = self.sock.getsockname()[1]
        self.peer_ip: str | None = None
        self.bad = 0
        self._inbox: deque[tuple[float, bytes, str]] = deque()
        self._outbox: deque[tuple[float, bytes, tuple[str, int]]] = deque()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self.run, name="sim", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        self.sock.close()

    def _dropped(self) -> bool:
        return self.loss > 0 and self.rng.random() < self.loss

    def run(self) -> None:
        period = 1.0 / settings.TELEMETRY_HZ
        next_tx = next_print = time.monotonic()
        while not self._stop.is_set():
            select.select([self.sock], [], [], 0.005)
            now = time.monotonic()
            self._receive(now)
            vnow = self._t0 + (now - self._t0) * self.time_scale     # vehicle clock
            with self.lock:
                while self._inbox and self._inbox[0][0] <= now:
                    _, data, ip = self._inbox.popleft()
                    try:
                        pkt = p.unpack_control(data)
                    except p.PacketError:
                        self.bad += 1
                        continue
                    self.peer_ip = ip
                    self.vehicle.on_control(pkt, vnow)
                self.vehicle.step(vnow)
                if now >= next_tx:
                    next_tx += period
                    if next_tx < now:
                        next_tx = now + period
                    if self.peer_ip and not self._dropped():
                        data = p.pack_telemetry(self.vehicle.telemetry(vnow))
                        self._outbox.append((now + self.latency, data, (self.peer_ip, self.telemetry_port)))
                if self.verbose and now >= next_print:
                    next_print = now + 1.0
                    print(self.vehicle.status_line(vnow), flush=True)
            while self._outbox and self._outbox[0][0] <= now:
                _, data, addr = self._outbox.popleft()
                try:
                    self.sock.sendto(data, addr)
                except OSError:
                    pass

    def _receive(self, now: float) -> None:
        while True:
            try:
                data, (ip, _port) = self.sock.recvfrom(256)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            if not self._dropped():
                self._inbox.append((now + self.latency, data, ip))
