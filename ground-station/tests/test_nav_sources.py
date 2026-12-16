"""Nav sources, model and recorder (no Qt, no hardware)."""

from __future__ import annotations

import builtins
from dataclasses import replace

import pytest

from sentinel_command import settings as S
from sentinel_command.blocks.nav.model import NavModel
from sentinel_command.blocks.nav.recorder import NavRecorder
from sentinel_command.blocks.nav.sources import (NavSample, ReplayNavSource, SerialNavSource, SourceError,
                                                 VehicleNavSource, make_source)
from sentinel_command.core import geo
from sentinel_command.core import protocol as p
from sentinel_command.core.nmea import make_gga, make_psnhdg
from sentinel_command.core.state import StateStore

HOME = S.SIM_HOME


class Clock:
    def __init__(self, t: float = 1000.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t


def sample(t: float = 0.0, e: float = 10.0, n: float = 0.0, **kw) -> NavSample:
    lat, lon = geo.offset_latlon(*HOME, e, n)
    base = dict(t=t, lat=lat, lon=lon, fix=1, sats=8, hdop=1.2, heading_deg=87.0, gps_present=True,
                compass_present=True, compass_calibrated=True, simulated=False, home=HOME, rth_state="idle")
    base.update(kw)
    return NavSample(**base)


# --- serial ---------------------------------------------------------------------------------

def test_serial_source_through_loop_url() -> None:
    pytest.importorskip("serial")
    clock = Clock()
    raw: list[str] = []
    src = SerialNavSource("loop://", 115200, on_raw=raw.append, clock=clock)
    src.open()
    try:
        lat, lon = geo.offset_latlon(*HOME, 5, 5)
        recorded = [make_gga("101500.00", lat, lon, 1, 9, 1.1), "# bench console line",
                    make_psnhdg(123.4, "QMC", True), "$GPGSV,garbage*00"]
        src.ser.write(("\r\n".join(recorded) + "\r\n").encode())
        s = src.read()
        assert s is not None and s.has_fix and s.sats == 9 and s.hdop == 1.1
        assert s.lat == pytest.approx(lat, abs=1e-6) and s.heading_deg == 123.4
        assert s.gps_present and s.compass_present and s.compass_calibrated and not s.simulated
        assert s.home is None and s.rth_state == "idle"                 # no vehicle state on serial
        assert len(raw) == 4                                             # raw lines go to the recorder
        # a partial line waits for its end
        src.ser.write(make_gga("101501.00", lat, lon, 1, 7, 1.3).encode()[:20])
        clock.t += 0.1
        assert src.read() is None
        # 3 s of silence -> GPS / compass reported absent
        clock.t += S.NAV_GPS_PRESENT_S + 0.5
        quiet = src.read()
        assert quiet is not None and not quiet.gps_present and not quiet.compass_present
        assert quiet.lat is None and quiet.heading_deg is None
    finally:
        src.close()


def test_bare_neo6m_gps_only() -> None:
    pytest.importorskip("serial")
    src = SerialNavSource("loop://", 9600, clock=Clock())
    src.open()
    src.ser.write((make_gga("101500.00", *HOME, 1, 6, 2.0) + "\r\n").encode())
    s = src.read()
    src.close()
    assert s.gps_present and not s.compass_present and s.heading_deg is None


def test_serial_open_errors(monkeypatch) -> None:
    pytest.importorskip("serial")
    with pytest.raises(SourceError, match="cannot open"):
        SerialNavSource("COM_DOES_NOT_EXIST_99").open()
    real_import = builtins.__import__

    def no_serial(name, *a, **kw):
        if name == "serial":
            raise ImportError("No module named 'serial'")
        return real_import(name, *a, **kw)

    monkeypatch.setattr(builtins, "__import__", no_serial)
    with pytest.raises(SourceError, match="pyserial not installed"):
        SerialNavSource("loop://").open()


def test_make_source() -> None:
    store = StateStore()
    assert isinstance(make_source("vehicle", store), VehicleNavSource)
    s = make_source("serial:COM5")
    assert isinstance(s, SerialNavSource) and (s.port, s.baud) == ("COM5", 115200)
    s = make_source("serial:/dev/ttyUSB0@9600")
    assert (s.port, s.baud) == ("/dev/ttyUSB0", 9600)
    assert isinstance(make_source("replay:x.csv"), ReplayNavSource)
    for bad in ("serial:", "replay:", "gps", "serial:COM5@fast"):
        with pytest.raises(SourceError):
            make_source(bad, store)


# --- vehicle ----------------------------------------------------------------------------------

def test_vehicle_source_from_packed_telemetry() -> None:
    store = StateStore()
    src = VehicleNavSource(store, clock=Clock(5.0))
    src.open()
    assert src.read() is None                                        # nothing received yet
    lat, lon = geo.offset_latlon(*HOME, 20, -10)
    pkt = p.TelemetryPacket(lat_e7=round(lat * 1e7), lon_e7=round(lon * 1e7), fix=1, sats=8, heading_cdeg=21450,
                            hdop_x10=12, nav_flags=p.NAV_GPS_PRESENT | p.NAV_COMPASS_PRESENT
                            | p.NAV_COMPASS_CALIBRATED | p.NAV_SIMULATED | p.NAV_HOME_SET,
                            home_lat_e7=round(HOME[0] * 1e7), home_lon_e7=round(HOME[1] * 1e7),
                            rth_state=p.RTH_CODES["drive"])
    store.update_telemetry(p.unpack_telemetry(p.pack_telemetry(pkt)))
    s = src.read()
    assert s is not None and s.t == 5.0
    assert s.lat == pytest.approx(lat, abs=1e-7) and s.heading_deg == 214.5 and s.hdop == 1.2
    assert s.simulated and s.compass_calibrated and s.home == pytest.approx(HOME) and s.rth_state == "drive"
    assert src.read() is None                                        # same packet: nothing new
    store.update_telemetry(p.unpack_telemetry(p.pack_telemetry(replace(pkt, fix=0, heading_cdeg=0xFFFF))))
    s2 = src.read()
    assert s2.lat is None and not s2.has_fix and s2.heading_deg is None


# --- replay + recorder ------------------------------------------------------------------------

def test_recorder_then_replay_timing(tmp_path) -> None:
    rec = NavRecorder(tmp_path, stamp="run")
    for k in range(3):
        rec.row(sample(t=100.0 + k, e=10.0 - k, simulated=True, rth_state="drive"))
    rec.close()
    assert rec.csv_path.exists() and rec.rows == 3
    header = rec.csv_path.read_text().splitlines()[0]
    assert header.startswith("t,lat,lon,fix,sats,hdop,heading,flags,rth_state")

    clock = Clock(50.0)
    src = ReplayNavSource(str(rec.csv_path), clock=clock)
    src.open()
    first = src.read()
    assert first is not None and first.t == 50.0 and first.simulated and first.rth_state == "drive"
    clock.t = 50.5
    assert src.read() is None                                        # next row is due at +1 s
    clock.t = 51.0
    assert src.read().lon == pytest.approx(geo.offset_latlon(*HOME, 9, 0)[1], abs=1e-7)
    clock.t = 52.7                                                   # catches up: only the newest
    third = src.read()
    assert third.lon == pytest.approx(geo.offset_latlon(*HOME, 8, 0)[1], abs=1e-7)
    clock.t = 52.9
    assert src.read() is None                                        # 1 s gap after the last row
    clock.t = 53.1                                                   # looped
    again = src.read()
    assert again is not None and again.lon == pytest.approx(first.lon)


def test_replay_raw_nmea(tmp_path) -> None:
    path = tmp_path / "run.nmea"
    lines = []
    for k in range(3):
        lat, lon = geo.offset_latlon(*HOME, k, 0)
        lines += [make_gga(f"1015{k:02d}.00", lat, lon, 1, 8, 1.0), make_psnhdg(90.0 + k)]
    path.write_text("\n".join(lines) + "\n")
    clock = Clock(0.0)
    src = ReplayNavSource(str(path), clock=clock)
    src.open()
    assert src.duration == pytest.approx(2.0)
    s = src.read()
    assert s.has_fix and s.heading_deg == 90.0 and s.gps_present
    clock.t = 2.0
    assert src.read().heading_deg == 92.0


def test_replay_errors(tmp_path) -> None:
    with pytest.raises(SourceError, match="not found"):
        ReplayNavSource(str(tmp_path / "nope.csv")).open()
    empty = tmp_path / "empty.csv"
    empty.write_text("t,lat,lon,fix,sats,hdop,heading,flags,rth_state\n")
    with pytest.raises(SourceError, match="no nav samples"):
        ReplayNavSource(str(empty)).open()


def test_recorder_raw_nmea(tmp_path) -> None:
    rec = NavRecorder(tmp_path, raw=True, stamp="s")
    rec.raw_line("$GPGGA,1*00")
    rec.close()
    assert (tmp_path / "s.nmea").read_text() == "$GPGGA,1*00\n"
    assert not (tmp_path / "s.csv").exists()                          # lazily created


# --- model --------------------------------------------------------------------------------------

def texts(alerts) -> list[str]:
    return [a.text for a in alerts]


def test_alert_transitions_logged_once() -> None:
    clock = Clock(0.0)
    m = NavModel("vehicle", clock=clock)
    m.update(sample(t=0.0, fix=0, lat=None, lon=None, sats=2, hdop=None, simulated=True))
    raised, cleared = m.changes()
    assert texts(raised) == ["SIMULATED NAV"] and cleared == []
    assert m.changes() == ([], [])                                   # nothing new: nothing logged
    clock.t = S.NAV_STARTUP_GRACE_S + 1                              # still no fix after the grace time
    m.update(sample(t=clock.t, fix=0, lat=None, lon=None, sats=2, hdop=None, simulated=True))
    assert texts(m.changes()[0]) == ["GPS: no fix"]
    clock.t += 1
    m.update(sample(t=clock.t, simulated=True))                      # good fix
    raised, cleared = m.changes()
    assert raised == [] and texts(cleared) == ["GPS: no fix"]
    clock.t += 1
    m.update(sample(t=clock.t, sats=4, simulated=True))
    assert texts(m.changes()[0]) == ["Weak fix"]
    clock.t += S.NAV_FIX_LOST_S + 0.5                                 # fix gone
    m.update(sample(t=clock.t, fix=0, lat=None, lon=None, simulated=True))
    raised, cleared = m.changes()
    assert texts(raised) == ["GPS lost"] and texts(cleared) == ["Weak fix"]
    assert "SIMULATED NAV" in texts(m.alerts())                      # never goes away while set


def test_compass_and_gps_presence_alerts() -> None:
    m = NavModel("vehicle", clock=Clock(0.0))
    m.update(sample(compass_present=False, heading_deg=None))
    assert "Compass missing" in texts(m.alerts())
    m.update(sample(compass_calibrated=False))
    assert "Compass not calibrated" in texts(m.alerts())
    m.update(sample(gps_present=False, fix=0, lat=None, lon=None))
    assert "GPS not detected" in texts(m.alerts())
    m.set_lost("COM5 lost")
    assert "Nav source lost" in texts(m.alerts())
    m.update(sample(rth_state="abort:no fix"))
    a = [x for x in m.alerts() if x.text.startswith("Return home")]
    assert a and a[0].text == "Return home: abort:no fix" and a[0].level == "alert"


def test_rth_ready_rules() -> None:
    clock = Clock(10.0)
    m = NavModel("vehicle", clock=clock)
    m.update(sample(t=10.0))
    assert m.rth_ready() == (True, "")
    for kw, reason in ((dict(sats=4), "satellites"), (dict(hdop=4.5), "HDOP"),
                       (dict(compass_present=False, heading_deg=None), "compass missing"),
                       (dict(compass_calibrated=False), "not calibrated"), (dict(home=None), "no home"),
                       (dict(fix=0, lat=None, lon=None), "no fix")):
        m2 = NavModel("vehicle", clock=clock)
        m2.update(sample(t=10.0, **kw))
        ok, why = m2.rth_ready()
        assert not ok and reason in why, (kw, why)
    serial = NavModel("serial", clock=clock)
    serial.update(sample(t=10.0, home=None))
    serial.local_home = HOME
    assert serial.rth_ready()[0] is False                           # only the vehicle can return home


def test_status_line_and_home_vector() -> None:
    m = NavModel("vehicle", clock=Clock(0.0))
    m.update(sample(e=0.0, n=12.4, heading_deg=87.0, hdop=1.2, sats=8))
    line = m.status_line()
    assert line.startswith("fix 3D · 8 sats · HDOP 1.2 · 3.0 m · hdg 87° · home 12.4 m @ 180")
    m2 = NavModel("serial", clock=Clock(0.0))
    for e in (1, 2, 3):
        m2.update(sample(e=e, home=None))
    assert "no local home" in m2.status_line()
    m2.local_home = m2.averaged_fix()                                # mean of e = 1, 2, 3 -> e = 2
    assert "local home 1.0 m" in m2.status_line()                   # robot at e = 3


def test_trail_is_bounded() -> None:
    m = NavModel("vehicle", clock=Clock(0.0))
    for k in range(S.NAV_TRAIL_POINTS + 50):
        m.update(sample(t=float(k), e=float(k)))
    assert len(m.trail) == S.NAV_TRAIL_POINTS


def test_replay_uses_the_recorded_home() -> None:
    m = NavModel("replay", clock=Clock(0.0))
    m.update(sample(e=18.0, n=-10.0, home=HOME))
    assert m.home == HOME and m.home_label == "recorded home"
    assert m.home_vector()[0] == pytest.approx(20.6, abs=0.1)
    m2 = NavModel("replay", clock=Clock(0.0))
    m2.update(sample(home=None))
    assert m2.home is None and m2.home_label == "local home"
