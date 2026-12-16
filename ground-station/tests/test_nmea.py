import pytest

from sentinel_command.core.nmea import (GGA, PSNHDG, RMC, NmeaParser, checksum, make_gga, make_psnhdg,
                                        with_checksum)

# Real-format lines (checksums computed by the well-known examples)
GGA_FIX = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"
RMC_FIX = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A"


def test_checksum_examples() -> None:
    assert checksum("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,") == 0x47
    assert with_checksum("PSNHDG,87.0,1,2,3,QMC,1").startswith("$PSNHDG,87.0")


def test_gga_with_fix() -> None:
    s = NmeaParser().parse(GGA_FIX)
    assert isinstance(s, GGA)
    assert s.lat == pytest.approx(48 + 7.038 / 60) and s.lon == pytest.approx(11 + 31.0 / 60)
    assert (s.quality, s.sats, s.hdop, s.utc) == (1, 8, 0.9, "123519")


def test_rmc() -> None:
    s = NmeaParser().parse(RMC_FIX)
    assert isinstance(s, RMC) and s.valid and s.course_deg == 84.4 and s.speed_kn == 22.4


def test_bad_checksum_counted_not_raised() -> None:
    p = NmeaParser()
    assert p.parse(GGA_FIX[:-2] + "00") is None
    assert p.bad_checksum == 1
    assert p.parse("garbage") is None and p.parse("$GPGGA,1,2") is None
    assert p.malformed == 2


def test_empty_no_fix_fields() -> None:
    line = with_checksum("GPGGA,000012.00,,,,,0,00,99.99,,,,,,")
    s = NmeaParser().parse(line)
    assert isinstance(s, GGA) and s.lat is None and s.lon is None and s.quality == 0 and s.sats == 0
    r = NmeaParser().parse(with_checksum("GPRMC,000012.00,V,,,,,,,281126,,,N"))
    assert isinstance(r, RMC) and not r.valid and r.lat is None


def test_gn_talker_and_southwest() -> None:
    line = with_checksum("GNGGA,101010.00,3352.1234,S,15112.5678,W,2,11,1.10,20.0,M,0.0,M,,")
    s = NmeaParser().parse(line)
    assert isinstance(s, GGA) and s.talker == "GN" and s.quality == 2
    assert s.lat < 0 and s.lon < 0


def test_psnhdg_and_empty_heading() -> None:
    p = NmeaParser()
    s = p.parse(with_checksum("PSNHDG,87.4,-120,340,-50,QMC,1"))
    assert s == PSNHDG(87.4, (-120.0, 340.0, -50.0), "QMC", True)
    e = p.parse(with_checksum("PSNHDG,,0,0,0,NONE,0"))
    assert isinstance(e, PSNHDG) and e.heading_deg is None and e.chip == "NONE" and not e.calibrated


def test_unknown_and_console_lines() -> None:
    p = NmeaParser()
    assert p.parse(with_checksum("GPGSV,3,1,11,03,03,111,00")) is None
    assert p.unknown == 1
    assert p.parse("# calibration saved") is None
    assert p.malformed == 0


def test_writers_round_trip() -> None:
    p = NmeaParser()
    g = p.parse(make_gga("101500.00", 40.3777, 49.892, 1, 9, 1.2))
    assert isinstance(g, GGA)
    assert g.lat == pytest.approx(40.3777, abs=1e-6) and g.lon == pytest.approx(49.892, abs=1e-6)
    assert g.sats == 9 and g.hdop == 1.2
    h = p.parse(make_psnhdg(None, "HMC", False))
    assert isinstance(h, PSNHDG) and h.heading_deg is None and h.chip == "HMC"
    n = p.parse(make_gga("101501.00", None, None, 0, 0, None))
    assert isinstance(n, GGA) and n.quality == 0
