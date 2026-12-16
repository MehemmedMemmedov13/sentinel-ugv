import struct

import pytest

from sentinel_command.core import protocol as p


def test_crc_known_vector() -> None:
    # CRC-16/CCITT-FALSE check value
    assert p.crc16_ccitt(b"123456789") == 0x29B1


def test_sizes() -> None:
    assert p.CONTROL_SIZE == 13
    assert p.TELEMETRY_SIZE == 59          # 48 + nav fields (hdop, nav_flags, home, rth_state)


def test_control_round_trip() -> None:
    pkt = p.ControlPacket(seq=65535, mode=p.Mode.MANUAL, left=-1000, right=750,
                          door=p.DoorCmd.OPEN, flags=p.FLAG_TAKE_CONTROL | p.FLAG_SET_HOME)
    data = p.pack_control(pkt)
    assert len(data) == p.CONTROL_SIZE
    assert p.unpack_control(data) == pkt


def test_telemetry_round_trip() -> None:
    pkt = p.TelemetryPacket(
        seq=12, mode=2, battery_mv=8200, sonar_left_mm=1500, sonar_right_mm=140,
        lidar_mm=0,
        radar=[p.RadarTarget(100, -200, 30), p.RadarTarget(), p.RadarTarget(-5, 5, -7)],
        lat_e7=-337_000_000, lon_e7=1_510_000_000, fix=1, sats=9, heading_cdeg=35999,
        door_state=p.DoorState.CLOSING, fault_flags=p.FAULT_OBSTACLE | p.FAULT_GPS_MISSING,
    )
    data = p.pack_telemetry(pkt)
    assert len(data) == p.TELEMETRY_SIZE
    assert p.unpack_telemetry(data) == pkt


def test_drive_clamped() -> None:
    data = p.pack_control(p.ControlPacket(left=5000, right=-5000))
    out = p.unpack_control(data)
    assert (out.left, out.right) == (1000, -1000)


def test_bad_crc_rejected() -> None:
    data = bytearray(p.pack_control(p.ControlPacket(mode=1)))
    data[4] ^= 0xFF
    with pytest.raises(p.PacketError, match="CRC"):
        p.unpack_control(bytes(data))


def test_bad_magic_rejected() -> None:
    body = struct.pack(p.CONTROL_FMT, 0x1234, 0, 0, 0, 0, 0, 0)
    data = body + struct.pack("<H", p.crc16_ccitt(body))
    with pytest.raises(p.PacketError, match="magic"):
        p.unpack_control(data)


def test_telemetry_magic_not_accepted_as_control() -> None:
    with pytest.raises(p.PacketError):
        p.unpack_control(p.pack_telemetry(p.TelemetryPacket()))


@pytest.mark.parametrize("cut", [0, 1, 12, 14])
def test_wrong_length_rejected(cut: int) -> None:
    data = p.pack_control(p.ControlPacket())
    bad = data[:cut] if cut < len(data) else data + b"\x00"
    with pytest.raises(p.PacketError, match="length"):
        p.unpack_control(bad)


def test_fault_names() -> None:
    assert p.fault_names(p.FAULT_OBSTACLE | p.FAULT_LOW_BATTERY) == ["Low battery", "Obstacle ahead"]


def test_nav_fields_round_trip() -> None:
    pkt = p.TelemetryPacket(
        seq=7, lat_e7=403_777_123, lon_e7=498_920_456, fix=1, sats=8, heading_cdeg=8740,
        hdop_x10=12, nav_flags=p.NAV_GPS_PRESENT | p.NAV_COMPASS_PRESENT | p.NAV_COMPASS_CALIBRATED
        | p.NAV_SIMULATED | p.NAV_HOME_SET,
        home_lat_e7=403_777_000, home_lon_e7=498_920_000, rth_state=p.RTH_CODES["drive"],
    )
    out = p.unpack_telemetry(p.pack_telemetry(pkt))
    assert out == pkt
    assert p.rth_name(out.rth_state) == "drive"


def test_nav_defaults_mean_unknown() -> None:
    out = p.unpack_telemetry(p.pack_telemetry(p.TelemetryPacket()))
    assert out.heading_cdeg == p.HEADING_INVALID == 0xFFFF
    assert out.hdop_x10 == p.HDOP_UNKNOWN == 255
    assert (out.home_lat_e7, out.home_lon_e7, out.rth_state, out.nav_flags) == (0, 0, 0, 0)


def test_rth_codes() -> None:
    assert p.rth_name(0) == "idle" and p.rth_name(3) == "arrived"
    assert p.rth_name(10) == "abort:no fix" and p.rth_name(14) == "abort:simulated nav"
    assert p.rth_name(19).startswith("abort")


def test_nav_fault_bits_single_source() -> None:
    both = p.NAV_GPS_PRESENT | p.NAV_COMPASS_PRESENT
    assert p.nav_fault_bits(both) == 0
    assert p.nav_fault_bits(p.NAV_COMPASS_PRESENT) == p.FAULT_GPS_MISSING
    assert p.nav_fault_bits(0) == p.FAULT_GPS_MISSING | p.FAULT_COMPASS_MISSING
    faults = p.FAULT_OBSTACLE | p.FAULT_GPS_MISSING | p.FAULT_CAMERA_MISSING
    assert p.with_nav_faults(faults, both) == p.FAULT_OBSTACLE | p.FAULT_CAMERA_MISSING
    assert p.with_nav_faults(p.FAULT_OBSTACLE, p.NAV_GPS_PRESENT) == p.FAULT_OBSTACLE | p.FAULT_COMPASS_MISSING


def test_vehicle_state_nav_helpers() -> None:
    from sentinel_command.core.state import StateStore

    store = StateStore()
    store.update_telemetry(p.TelemetryPacket(heading_cdeg=9000, hdop_x10=15, nav_flags=p.NAV_HOME_SET,
                                             home_lat_e7=403_777_000, home_lon_e7=498_920_000, rth_state=1))
    s = store.snapshot()
    assert s.heading_deg == 90.0 and s.hdop == 1.5 and s.home == (40.3777, 49.892) and s.rth_name == "align"
    store.update_telemetry(p.TelemetryPacket())
    s = store.snapshot()
    assert s.heading_deg is None and s.hdop is None and s.home is None
