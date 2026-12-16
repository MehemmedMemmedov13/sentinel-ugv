"""Sentinel ICD v0.3 draft: packet layouts, pack/unpack and CRC16.

All packets are UDP, little-endian, and end with CRC16-CCITT (poly 0x1021,
init 0xFFFF) over every byte before it. ``unpack_*`` raises ``PacketError`` on
wrong length, magic or CRC; the link counts those as bad packets.

Extension point: a new sensor adds its fields here (and in ``VehicleState``)
only. Extend ``TELEMETRY_FMT``, ``TelemetryPacket`` and the two telemetry
functions together, and bump the ICD version.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from enum import IntEnum

# --- Constants ----------------------------------------------------------------

CONTROL_MAGIC = 0x5345           # "SE"
TELEMETRY_MAGIC = 0x5354         # "ST"  # PROPOSED (ICD)

DRIVE_LIMIT = 1000
RADAR_TARGETS = 3


class Mode(IntEnum):
    STOP = 0
    MANUAL = 1
    RETURN_HOME = 2


class DoorCmd(IntEnum):
    HOLD = 0
    OPEN = 1
    CLOSE = 2


class DoorState(IntEnum):  # PROPOSED (ICD)
    CLOSED = 0
    OPENING = 1
    OPEN = 2
    CLOSING = 3
    UNKNOWN = 255


# Control flags
FLAG_TAKE_CONTROL = 1 << 0
FLAG_SET_HOME = 1 << 1

# Telemetry fault flags  # PROPOSED (ICD)
FAULT_LINK_TIMEOUT = 1 << 0
FAULT_LOW_BATTERY = 1 << 1       # < 7.0 V
FAULT_CRITICAL_BATTERY = 1 << 2  # < 6.4 V
FAULT_OBSTACLE = 1 << 3
FAULT_SPEED_LIMITED = 1 << 4
FAULT_RADAR_MISSING = 1 << 8
FAULT_LIDAR_MISSING = 1 << 9
FAULT_GPS_MISSING = 1 << 10
FAULT_COMPASS_MISSING = 1 << 11
FAULT_CAMERA_MISSING = 1 << 12

FAULT_NAMES: dict[int, str] = {
    FAULT_LINK_TIMEOUT: "Vehicle link timeout",
    FAULT_LOW_BATTERY: "Low battery",
    FAULT_CRITICAL_BATTERY: "Critical battery",
    FAULT_OBSTACLE: "Obstacle ahead",
    FAULT_SPEED_LIMITED: "Speed limited",
    FAULT_RADAR_MISSING: "Radar missing",
    FAULT_LIDAR_MISSING: "Lidar missing",
    FAULT_GPS_MISSING: "GPS missing",
    FAULT_COMPASS_MISSING: "Compass missing",
    FAULT_CAMERA_MISSING: "Camera missing",
}


def fault_names(flags: int) -> list[str]:
    """Human-readable names of the bits set in ``flags``."""
    return [name for bit, name in FAULT_NAMES.items() if flags & bit]


# --- Navigation fields  # PROPOSED (ICD) -- see proposals/ICD-groundstation-nav.md -----

HEADING_INVALID = 0xFFFF         # heading_cdeg: compass missing / not valid
HDOP_UNKNOWN = 255               # hdop_x10

NAV_GPS_PRESENT = 1 << 0         # GPS module talking (NMEA arriving)
NAV_COMPASS_PRESENT = 1 << 1
NAV_COMPASS_CALIBRATED = 1 << 2
NAV_SIMULATED = 1 << 3           # data comes from a simulator: always shown, never hidden
NAV_HOME_SET = 1 << 4

RTH_STATES: dict[int, str] = {
    0: "idle",
    1: "align",
    2: "drive",
    3: "arrived",
    10: "abort:no fix",
    11: "abort:weak fix",
    12: "abort:no compass",
    13: "abort:obstacle",
    14: "abort:simulated nav",
}
RTH_CODES: dict[str, int] = {v: k for k, v in RTH_STATES.items()}


def rth_name(code: int) -> str:
    return RTH_STATES.get(code, f"abort:code {code}" if code >= 10 else f"unknown {code}")


def nav_fault_bits(nav_flags: int) -> int:
    """The GPS / compass "missing" fault bits, derived from ``nav_flags``.

    ``nav_flags`` is the single source of truth: every producer (fake vehicle,
    firmware) sets nav_flags and calls this to fill those two fault bits."""
    bits = 0
    if not nav_flags & NAV_GPS_PRESENT:
        bits |= FAULT_GPS_MISSING
    if not nav_flags & NAV_COMPASS_PRESENT:
        bits |= FAULT_COMPASS_MISSING
    return bits


def with_nav_faults(fault_flags: int, nav_flags: int) -> int:
    """``fault_flags`` with its GPS/compass bits replaced by ``nav_fault_bits``."""
    return (fault_flags & ~(FAULT_GPS_MISSING | FAULT_COMPASS_MISSING)) | nav_fault_bits(nav_flags)


# --- Struct layouts (CRC excluded) ----------------------------------------------

# magic, seq, mode, left, right, door, flags
CONTROL_FMT = "<HHBhhBB"
# magic, seq, mode, battery_mV, sonar_l, sonar_r, lidar, 3x(x, y, speed),
# lat, lon, fix, sats, heading_cdeg, door_state, fault_flags,
# hdop_x10, nav_flags, home_lat, home_lon, rth_state   # PROPOSED (ICD): nav fields appended
TELEMETRY_FMT = "<HHBHHHH" + "hhh" * RADAR_TARGETS + "iiBBHBH" + "BBiiB"

CRC_SIZE = 2
CONTROL_SIZE = struct.calcsize(CONTROL_FMT) + CRC_SIZE
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FMT) + CRC_SIZE


class PacketError(ValueError):
    """Raised for a packet with the wrong length, magic or CRC."""


# --- CRC ------------------------------------------------------------------------

def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC16-CCITT (poly 0x1021, init 0xFFFF, no reflection, no xor-out)."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def _seal(body: bytes) -> bytes:
    return body + struct.pack("<H", crc16_ccitt(body))


def _open(data: bytes, size: int, magic: int) -> bytes:
    if len(data) != size:
        raise PacketError(f"wrong length {len(data)} (expected {size})")
    body, (crc,) = data[:-CRC_SIZE], struct.unpack("<H", data[-CRC_SIZE:])
    if crc16_ccitt(body) != crc:
        raise PacketError("bad CRC")
    (got_magic,) = struct.unpack_from("<H", body)
    if got_magic != magic:
        raise PacketError(f"bad magic 0x{got_magic:04X}")
    return body


def clamp_drive(value: int) -> int:
    return max(-DRIVE_LIMIT, min(DRIVE_LIMIT, int(value)))


# --- Control packet ---------------------------------------------------------------

@dataclass
class ControlPacket:
    seq: int = 0
    mode: int = Mode.STOP
    left: int = 0
    right: int = 0
    door: int = DoorCmd.HOLD
    flags: int = 0


def pack_control(pkt: ControlPacket) -> bytes:
    """Pack a control packet; drive values are clamped to +/-1000."""
    body = struct.pack(
        CONTROL_FMT,
        CONTROL_MAGIC,
        pkt.seq & 0xFFFF,
        int(pkt.mode) & 0xFF,
        clamp_drive(pkt.left),
        clamp_drive(pkt.right),
        int(pkt.door) & 0xFF,
        pkt.flags & 0xFF,
    )
    return _seal(body)


def unpack_control(data: bytes) -> ControlPacket:
    body = _open(data, CONTROL_SIZE, CONTROL_MAGIC)
    _, seq, mode, left, right, door, flags = struct.unpack(CONTROL_FMT, body)
    return ControlPacket(seq, mode, clamp_drive(left), clamp_drive(right), door, flags)


# --- Telemetry packet -------------------------------------------------------------

@dataclass
class RadarTarget:
    x_mm: int = 0
    y_mm: int = 0
    speed_cms: int = 0


def _no_targets() -> list[RadarTarget]:
    return [RadarTarget() for _ in range(RADAR_TARGETS)]


@dataclass
class TelemetryPacket:
    """Values not yet measured are 0 (no echo, no fix, no targets)."""

    seq: int = 0
    mode: int = Mode.STOP
    battery_mv: int = 0
    sonar_left_mm: int = 0
    sonar_right_mm: int = 0
    lidar_mm: int = 0
    radar: list[RadarTarget] = field(default_factory=_no_targets)
    lat_e7: int = 0
    lon_e7: int = 0
    fix: int = 0
    sats: int = 0
    heading_cdeg: int = HEADING_INVALID
    door_state: int = DoorState.UNKNOWN
    fault_flags: int = 0
    hdop_x10: int = HDOP_UNKNOWN          # PROPOSED (ICD)
    nav_flags: int = 0                    # PROPOSED (ICD)
    home_lat_e7: int = 0                  # PROPOSED (ICD) 0,0 = not set
    home_lon_e7: int = 0
    rth_state: int = 0                    # PROPOSED (ICD) see RTH_STATES


def pack_telemetry(pkt: TelemetryPacket) -> bytes:
    targets = (list(pkt.radar) + _no_targets())[:RADAR_TARGETS]
    radar_vals: list[int] = []
    for t in targets:
        radar_vals += [t.x_mm, t.y_mm, t.speed_cms]
    body = struct.pack(
        TELEMETRY_FMT,
        TELEMETRY_MAGIC,
        pkt.seq & 0xFFFF,
        int(pkt.mode) & 0xFF,
        pkt.battery_mv,
        pkt.sonar_left_mm,
        pkt.sonar_right_mm,
        pkt.lidar_mm,
        *radar_vals,
        pkt.lat_e7,
        pkt.lon_e7,
        pkt.fix,
        pkt.sats,
        pkt.heading_cdeg & 0xFFFF,
        int(pkt.door_state) & 0xFF,
        pkt.fault_flags & 0xFFFF,
        min(255, max(0, pkt.hdop_x10)),
        pkt.nav_flags & 0xFF,
        pkt.home_lat_e7,
        pkt.home_lon_e7,
        pkt.rth_state & 0xFF,
    )
    return _seal(body)


def unpack_telemetry(data: bytes) -> TelemetryPacket:
    body = _open(data, TELEMETRY_SIZE, TELEMETRY_MAGIC)
    v = struct.unpack(TELEMETRY_FMT, body)
    _, seq, mode, batt, s_l, s_r, lidar = v[:7]
    r = v[7 : 7 + 3 * RADAR_TARGETS]
    radar = [RadarTarget(*r[i : i + 3]) for i in range(0, len(r), 3)]
    (lat, lon, fix, sats, heading, door, faults,
     hdop, nav_flags, home_lat, home_lon, rth) = v[7 + 3 * RADAR_TARGETS :]
    return TelemetryPacket(
        seq, mode, batt, s_l, s_r, lidar, radar, lat, lon, fix, sats, heading, door, faults,
        hdop, nav_flags, home_lat, home_lon, rth,
    )
