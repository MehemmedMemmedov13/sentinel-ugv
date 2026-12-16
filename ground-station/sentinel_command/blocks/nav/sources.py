"""Nav sources for the nav block. No Qt.

Every source implements ``NavSource``: ``open()`` (raises ``SourceError`` with
a readable message), ``read()`` (the newest ``NavSample``, or None if nothing
new) and ``close()``. ``read()`` never blocks for long; the worker / block polls it.

  "vehicle"               VehicleNavSource: nav fields of vehicle telemetry (StateStore)
  "serial:<port>[@baud]"  SerialNavSource: NMEA + $PSNHDG from firmware/nav_bench over USB
                          (pyserial URLs work too, e.g. "serial:loop://" in tests)
  "replay:<path>"         ReplayNavSource: a recorded .csv (NavRecorder) or raw .nmea, looped

Extension point: another receiver (u-blox UBX binary, RTK base) is one more
class with these three methods plus a branch in ``make_source``.
"""

from __future__ import annotations

import csv
import math
import time
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Protocol

from sentinel_command import settings
from sentinel_command.core import protocol as p
from sentinel_command.core.nmea import GGA, PSNHDG, RMC, NmeaParser
from sentinel_command.core.state import StateStore, VehicleState

Clock = Callable[[], float]


@dataclass(frozen=True)
class NavSample:
    t: float                      # monotonic seconds, laptop clock
    lat: float | None             # degrees, None = no fix
    lon: float | None
    fix: int                      # 0 none, 1 GPS, 2 DGPS/SBAS (GGA quality)
    sats: int
    hdop: float | None
    heading_deg: float | None     # true heading (declination applied), None = invalid/missing
    gps_present: bool             # module talking at all (NMEA arriving)
    compass_present: bool
    compass_calibrated: bool
    simulated: bool               # data comes from a simulator, never ignore this
    home: tuple[float, float] | None
    rth_state: str                # "idle", "align", "drive", "arrived", "abort:<reason>"

    @property
    def has_fix(self) -> bool:
        return self.fix > 0 and self.lat is not None and self.lon is not None

    def nav_flags(self) -> int:
        """The ICD nav_flags bits for this sample (used by the recorder)."""
        f = 0
        if self.gps_present:
            f |= p.NAV_GPS_PRESENT
        if self.compass_present:
            f |= p.NAV_COMPASS_PRESENT
        if self.compass_calibrated:
            f |= p.NAV_COMPASS_CALIBRATED
        if self.simulated:
            f |= p.NAV_SIMULATED
        if self.home is not None:
            f |= p.NAV_HOME_SET
        return f


class SourceError(RuntimeError):
    """A nav source could not be opened or broke; the message is shown to the operator."""


class NavSource(Protocol):
    name: str

    def open(self) -> None: ...                 # raises SourceError with a readable message
    def read(self) -> NavSample | None: ...     # newest sample, or None if nothing new / timeout
    def close(self) -> None: ...


# --- vehicle ------------------------------------------------------------------------------

def sample_from_state(s: VehicleState, t: float) -> NavSample:
    """VehicleState telemetry -> NavSample."""
    has_fix = s.fix > 0
    flags = s.nav_flags
    return NavSample(
        t=t,
        lat=s.lat_e7 / 1e7 if has_fix else None,
        lon=s.lon_e7 / 1e7 if has_fix else None,
        fix=s.fix,
        sats=s.sats,
        hdop=s.hdop,
        heading_deg=s.heading_deg,
        gps_present=bool(flags & p.NAV_GPS_PRESENT),
        compass_present=bool(flags & p.NAV_COMPASS_PRESENT),
        compass_calibrated=bool(flags & p.NAV_COMPASS_CALIBRATED),
        simulated=bool(flags & p.NAV_SIMULATED),
        home=s.home,
        rth_state=s.rth_name,
    )


class VehicleNavSource:
    """Reads the nav fields of the newest telemetry. No thread needed."""

    name = "vehicle"

    def __init__(self, store: StateStore, clock: Clock = time.monotonic) -> None:
        self.store = store
        self.clock = clock
        self._last_rx = -1

    def open(self) -> None:
        self._last_rx = -1

    def read(self) -> NavSample | None:
        s = self.store.snapshot()
        if not s.has_telemetry or s.rx_count == self._last_rx:
            return None
        self._last_rx = s.rx_count
        return sample_from_state(s, self.clock())

    def close(self) -> None:
        pass


# --- NMEA accumulation (serial and .nmea replay) ------------------------------------------

class NmeaAccumulator:
    """Folds GGA / RMC / $PSNHDG lines into the newest NavSample."""

    def __init__(self, declination_deg: float = 0.0) -> None:
        self.parser = NmeaParser()
        self.declination = declination_deg
        self.lat: float | None = None
        self.lon: float | None = None
        self.fix = 0
        self.sats = 0
        self.hdop: float | None = None
        self.heading: float | None = None
        self.chip = "NONE"
        self.calibrated = False
        self.last_gps_t: float | None = None
        self.last_hdg_t: float | None = None
        self.gga_utc = ""

    def feed(self, line: str, t: float) -> bool:
        """Returns True when the line changed the sample."""
        s = self.parser.parse(line)
        if isinstance(s, GGA):
            self.last_gps_t, self.gga_utc = t, s.utc
            self.fix, self.sats, self.hdop = s.quality, s.sats, s.hdop
            self.lat, self.lon = (s.lat, s.lon) if s.quality > 0 else (None, None)
            return True
        if isinstance(s, RMC):
            self.last_gps_t = t
            if not s.valid:
                self.fix, self.lat, self.lon = 0, None, None
            return True
        if isinstance(s, PSNHDG):
            self.last_hdg_t = t
            self.chip, self.calibrated = s.chip, s.calibrated
            heading = s.heading_deg
            if heading is None and s.mag is not None and s.calibrated and s.chip != "NONE":
                # raw logs: heading from the magnetometer + declination (no axis map, flat)
                heading = (math.degrees(math.atan2(s.mag[1], s.mag[0])) + self.declination) % 360
            self.heading = heading
            return True
        return False

    def sample(self, t: float, simulated: bool = False,
               home: tuple[float, float] | None = None) -> NavSample:
        gps_present = self.last_gps_t is not None and t - self.last_gps_t < settings.NAV_GPS_PRESENT_S
        compass_present = self.chip in ("QMC", "HMC") and self.last_hdg_t is not None \
            and t - self.last_hdg_t < settings.NAV_GPS_PRESENT_S
        return NavSample(
            t=t, lat=self.lat if gps_present else None, lon=self.lon if gps_present else None,
            fix=self.fix if gps_present else 0, sats=self.sats if gps_present else 0,
            hdop=self.hdop if gps_present else None,
            heading_deg=self.heading if compass_present else None,
            gps_present=gps_present, compass_present=compass_present,
            compass_calibrated=compass_present and self.calibrated,
            simulated=simulated, home=home, rth_state="idle",
        )


# --- serial ---------------------------------------------------------------------------------

def _serial_module() -> Any:
    try:
        import serial
    except ImportError as e:
        raise SourceError("pyserial not installed: pip install -e .[nav]") from e
    return serial


class SerialNavSource:
    """NMEA (+ $PSNHDG) over USB serial. ``read()`` drains what has arrived,
    parses every complete line and returns only the newest sample."""

    def __init__(self, port: str, baud: int = settings.NAV_SERIAL_BAUD,
                 on_raw: Callable[[str], None] | None = None, clock: Clock = time.monotonic) -> None:
        self.port, self.baud = port, baud
        self.name = f"serial:{port}@{baud}"
        self.on_raw = on_raw
        self.clock = clock
        self.ser: Any = None
        self.acc = NmeaAccumulator()
        self._buf = b""
        self._last_emit = 0.0

    def open(self) -> None:
        serial = _serial_module()
        self.close()
        try:
            self.ser = serial.serial_for_url(self.port, baudrate=self.baud, timeout=0)
        except (serial.SerialException, ValueError, OSError) as e:
            raise SourceError(f"cannot open {self.port}: {e}") from e
        self.acc = NmeaAccumulator()
        self._buf = b""

    def read(self) -> NavSample | None:
        if self.ser is None:
            raise SourceError("not open")
        serial = _serial_module()
        try:
            data = self.ser.read(max(1, self.ser.in_waiting))
        except (serial.SerialException, OSError, TypeError, AttributeError) as e:
            raise SourceError(f"{self.port} lost: {e}") from e
        now = self.clock()
        changed = False
        if data:
            self._buf += data
            *lines, self._buf = self._buf.split(b"\n")
            if len(self._buf) > 4096:                        # no newline ever: not NMEA
                self._buf = b""
            for raw in lines:
                line = raw.decode("ascii", "replace").strip()
                if not line:
                    continue
                if self.on_raw is not None:
                    self.on_raw(line)
                changed |= self.acc.feed(line, now)
        # also emit once a second while silent, so "GPS not detected" can show
        if changed or now - self._last_emit >= 1.0:
            self._last_emit = now
            return self.acc.sample(now)
        return None

    def close(self) -> None:
        ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:  # noqa: BLE001
                pass


# --- replay ---------------------------------------------------------------------------------

@dataclass(frozen=True)
class _Row:
    offset: float          # seconds from the start of the log
    sample: NavSample      # with t = 0 (replaced on read)


def _opt_float(v: str) -> float | None:
    return float(v) if v not in ("", "None", "nan") else None


def _load_csv(path: Path) -> list[_Row]:
    rows: list[_Row] = []
    with path.open(newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            flags = int(r.get("flags") or 0)
            lat, lon = _opt_float(r["lat"]), _opt_float(r["lon"])
            home_lat, home_lon = _opt_float(r.get("home_lat", "")), _opt_float(r.get("home_lon", ""))
            rows.append(_Row(float(r["t"]), NavSample(
                t=0.0, lat=lat, lon=lon, fix=int(r["fix"] or 0), sats=int(r["sats"] or 0),
                hdop=_opt_float(r["hdop"]), heading_deg=_opt_float(r["heading"]),
                gps_present=bool(flags & p.NAV_GPS_PRESENT),
                compass_present=bool(flags & p.NAV_COMPASS_PRESENT),
                compass_calibrated=bool(flags & p.NAV_COMPASS_CALIBRATED),
                simulated=bool(flags & p.NAV_SIMULATED),
                home=(home_lat, home_lon) if home_lat is not None and home_lon is not None else None,
                rth_state=r.get("rth_state") or "idle")))
    return rows


def _utc_seconds(utc: str) -> float | None:
    try:
        return int(utc[0:2]) * 3600 + int(utc[2:4]) * 60 + float(utc[4:])
    except (ValueError, IndexError):
        return None


def _load_nmea(path: Path) -> list[_Row]:
    """Raw NMEA: each new GGA time starts an epoch; timing from the GGA UTC field."""
    acc = NmeaAccumulator(declination_deg=settings.NAV_DECLINATION_DEG)
    rows: list[_Row] = []
    t0: float | None = None
    epoch_t = 0.0
    with path.open(encoding="ascii", errors="replace") as fh:
        for line in fh:
            s = acc.parser.parse(line)
            if s is None:
                continue
            if isinstance(s, GGA):
                sec = _utc_seconds(s.utc)
                if sec is not None:
                    t0 = sec if t0 is None else t0
                    epoch_t = (sec - t0) % 86400
            acc.feed(line, epoch_t)
            rows.append(_Row(epoch_t, replace(acc.sample(epoch_t), t=0.0)))
    return rows


class ReplayNavSource:
    """Plays a recorded log at its original timing, looped."""

    def __init__(self, path: str, clock: Clock = time.monotonic, loop: bool = True) -> None:
        self.path = Path(path)
        self.name = f"replay:{path}"
        self.clock = clock
        self.loop = loop
        self.rows: list[_Row] = []
        self._t0 = 0.0
        self._next = 0

    def open(self) -> None:
        if not self.path.exists():
            raise SourceError(f"replay file not found: {self.path}")
        try:
            rows = _load_nmea(self.path) if self.path.suffix.lower() in (".nmea", ".txt", ".log") \
                else _load_csv(self.path)
        except (OSError, ValueError, KeyError) as e:
            raise SourceError(f"cannot read {self.path.name}: {e}") from e
        if not rows:
            raise SourceError(f"{self.path.name} has no nav samples")
        self.rows = rows
        self._t0, self._next = self.clock(), 0

    @property
    def duration(self) -> float:
        return self.rows[-1].offset if self.rows else 0.0

    def read(self) -> NavSample | None:
        if not self.rows:
            raise SourceError("not open")
        now = self.clock()
        elapsed = now - self._t0
        if self._next >= len(self.rows):
            if not self.loop:
                return None
            gap = max(1.0, self.duration / max(1, len(self.rows) - 1))
            if elapsed < self.duration + gap:
                return None
            self._t0, self._next = now, 0                     # loop
            elapsed = 0.0
        newest: _Row | None = None
        while self._next < len(self.rows) and self.rows[self._next].offset <= elapsed:
            newest = self.rows[self._next]
            self._next += 1
        return replace(newest.sample, t=now) if newest else None

    def close(self) -> None:
        pass


# --- factory --------------------------------------------------------------------------------

def make_source(spec: str, store: StateStore | None = None,
                on_raw: Callable[[str], None] | None = None) -> NavSource:
    """Build a source from a ``NAV_SOURCE`` string."""
    spec = spec.strip()
    kind, _, arg = spec.partition(":")
    kind = kind.lower()
    if kind == "vehicle":
        if store is None:
            raise SourceError("vehicle source needs the StateStore")
        return VehicleNavSource(store)
    if kind == "serial":
        if not arg:
            raise SourceError("serial needs a port, e.g. serial:COM5@115200")
        port, _, baud = arg.rpartition("@") if "@" in arg else (arg, "", "")
        try:
            return SerialNavSource(port, int(baud) if baud else settings.NAV_SERIAL_BAUD, on_raw=on_raw)
        except ValueError as e:
            raise SourceError(f"bad baud rate in {spec!r}") from e
    if kind == "replay":
        if not arg:
            raise SourceError("replay needs a file, e.g. replay:logs/nav/20261130_101500.csv")
        return ReplayNavSource(arg)
    raise SourceError(f"unknown nav source {spec!r} (use vehicle, serial:<port>[@baud] or replay:<path>)")
