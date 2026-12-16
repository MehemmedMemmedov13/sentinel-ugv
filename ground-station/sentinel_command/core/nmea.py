"""NMEA 0183 parser (GGA, RMC) plus Sentinel ``$PSNHDG``. No Qt, no dependencies.

``$PSNHDG,<heading_true_deg|empty>,<mx>,<my>,<mz>,<chip:QMC|HMC|NONE>,<cal:0|1>*CS``
is sent by ``firmware/nav_bench`` at 10 Hz next to the GPS sentences.

Bad checksums, unknown sentences and garbage are counted, never raised.
Lines starting with ``#`` (bench console replies) are ignored.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class GGA:
    talker: str
    utc: str                 # hhmmss.ss ("" when empty)
    lat: float | None
    lon: float | None
    quality: int             # 0 none, 1 GPS, 2 DGPS/SBAS, 6 dead reckoning ...
    sats: int
    hdop: float | None
    alt_m: float | None


@dataclass(frozen=True)
class RMC:
    talker: str
    utc: str
    valid: bool              # status "A"
    lat: float | None
    lon: float | None
    speed_kn: float | None
    course_deg: float | None


@dataclass(frozen=True)
class PSNHDG:
    heading_deg: float | None          # true heading, None = invalid
    mag: tuple[float, float, float] | None
    chip: str                          # "QMC" | "HMC" | "NONE"
    calibrated: bool


Sentence = GGA | RMC | PSNHDG


def checksum(body: str) -> int:
    """XOR of every character between '$' and '*'."""
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs


def with_checksum(body: str) -> str:
    """``"GPGGA,..."`` -> ``"$GPGGA,...*CS"`` (handy for tests and the simulator)."""
    return f"${body}*{checksum(body):02X}"


def _float(s: str) -> float | None:
    try:
        return float(s) if s else None
    except ValueError:
        return None


def _int(s: str, default: int = 0) -> int:
    try:
        return int(s) if s else default
    except ValueError:
        return default


def _coord(value: str, hemi: str, deg_digits: int) -> float | None:
    """ddmm.mmmm / dddmm.mmmm + N/S/E/W -> signed degrees."""
    if not value or not hemi or len(value) < deg_digits + 2:
        return None
    try:
        deg = int(value[:deg_digits])
        minutes = float(value[deg_digits:])
    except ValueError:
        return None
    out = deg + minutes / 60.0
    return -out if hemi in ("S", "W") else out


class NmeaParser:
    """Stateless per line, but keeps counters."""

    def __init__(self) -> None:
        self.ok = 0
        self.bad_checksum = 0
        self.malformed = 0
        self.unknown = 0

    def parse(self, line: str) -> Sentence | None:
        line = line.strip()
        if not line or line.startswith("#"):
            return None
        if not line.startswith("$") or "*" not in line:
            self.malformed += 1
            return None
        body, _, cs = line[1:].rpartition("*")
        try:
            if int(cs[:2], 16) != checksum(body):
                self.bad_checksum += 1
                return None
        except ValueError:
            self.malformed += 1
            return None
        f = body.split(",")
        tag = f[0]
        try:
            if tag == "PSNHDG":
                out: Sentence | None = self._psnhdg(f)
            elif len(tag) == 5 and tag[2:] == "GGA":
                out = self._gga(tag[:2], f)
            elif len(tag) == 5 and tag[2:] == "RMC":
                out = self._rmc(tag[:2], f)
            else:
                self.unknown += 1
                return None
        except IndexError:
            self.malformed += 1
            return None
        self.ok += 1
        return out

    @staticmethod
    def _gga(talker: str, f: list[str]) -> GGA:
        return GGA(talker, f[1], _coord(f[2], f[3], 2), _coord(f[4], f[5], 3),
                   _int(f[6]), _int(f[7]), _float(f[8]), _float(f[9]))

    @staticmethod
    def _rmc(talker: str, f: list[str]) -> RMC:
        valid = f[2] == "A"
        return RMC(talker, f[1], valid, _coord(f[3], f[4], 2), _coord(f[5], f[6], 3),
                   _float(f[7]), _float(f[8]))

    @staticmethod
    def _psnhdg(f: list[str]) -> PSNHDG:
        heading = _float(f[1])
        mx, my, mz = _float(f[2]), _float(f[3]), _float(f[4])
        mag = (mx, my, mz) if None not in (mx, my, mz) else None
        chip = f[5] if len(f) > 5 and f[5] else "NONE"
        cal = len(f) > 6 and f[6] == "1"
        return PSNHDG(heading, mag, chip, cal)  # type: ignore[arg-type]


def format_coord(deg: float, is_lat: bool) -> tuple[str, str]:
    """Signed degrees -> (ddmm.mmmmm, hemisphere) for writing NMEA."""
    hemi = ("N" if deg >= 0 else "S") if is_lat else ("E" if deg >= 0 else "W")
    deg = abs(deg)
    d = int(deg)
    m = (deg - d) * 60
    width = 2 if is_lat else 3
    return f"{d:0{width}d}{m:08.5f}", hemi


def make_gga(utc: str, lat: float | None, lon: float | None, quality: int, sats: int,
             hdop: float | None, talker: str = "GP") -> str:
    """Build a GGA line (used by tests, the simulator and recordings)."""
    if lat is None or lon is None or quality == 0:
        body = f"{talker}GGA,{utc},,,,,0,{sats:02d},{'' if hdop is None else f'{hdop:.1f}'},,M,,M,,"
    else:
        la, ns = format_coord(lat, True)
        lo, ew = format_coord(lon, False)
        body = (f"{talker}GGA,{utc},{la},{ns},{lo},{ew},{quality},{sats:02d},"
                f"{'' if hdop is None else f'{hdop:.1f}'},10.0,M,0.0,M,,")
    return with_checksum(body)


def make_psnhdg(heading: float | None, chip: str = "QMC", calibrated: bool = True,
                mag: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> str:
    h = "" if heading is None else f"{heading:.1f}"
    return with_checksum(f"PSNHDG,{h},{mag[0]:.0f},{mag[1]:.0f},{mag[2]:.0f},{chip},{int(calibrated)}")
