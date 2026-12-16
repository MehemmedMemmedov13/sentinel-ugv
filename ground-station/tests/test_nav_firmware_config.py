"""The firmware's nav_config.h must match settings.py; every firmware file says it is untested."""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from sentinel_command import settings

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "firmware" / "lib" / "SentinelNav"
CONFIG = LIB / "nav_config.h"
FORBIDDEN_PINS = {0, 3, 19, 20, 45, 46, *range(26, 33)}       # strapping, USB, flash/PSRAM on the ESP32-S3


def defines() -> dict[str, str]:
    out = {}
    for m in re.finditer(r"^\s*#define\s+(\w+)\s+([^\s/]+)", CONFIG.read_text(), re.MULTILINE):
        out[m.group(1)] = m.group(2)
    return out


def number(text: str) -> float:
    return float(text.rstrip("fF"))


RTH_NAMES = [n for n in dir(settings) if n.startswith("RTH_")]


def test_all_rth_settings_present_in_header() -> None:
    d = defines()
    assert RTH_NAMES, "no RTH_* settings?"
    missing = [n for n in RTH_NAMES if n not in d]
    assert not missing, f"nav_config.h lacks {missing}"


@pytest.mark.parametrize("name", RTH_NAMES)
def test_rth_values_match(name: str) -> None:
    assert number(defines()[name]) == pytest.approx(float(getattr(settings, name))), name


def test_declination_matches() -> None:
    assert number(defines()["NAV_DECLINATION_DEG"]) == settings.NAV_DECLINATION_DEG


def test_pins_avoid_strapping_usb_and_flash() -> None:
    d = defines()
    pins = {int(d[k]) for k in ("NAV_GPS_RX_PIN", "NAV_GPS_TX_PIN", "NAV_I2C_SDA_PIN", "NAV_I2C_SCL_PIN")}
    assert pins == {18, 17, 8, 9}
    assert not pins & FORBIDDEN_PINS


def test_every_firmware_file_says_untested() -> None:
    files = [p for p in (ROOT / "firmware").rglob("*")
             if p.suffix in (".h", ".cpp", ".ino", ".md") and p.name != "secrets.example.h"]
    assert len(files) >= 9
    for f in files:
        assert "untested on hardware" in f.read_text(encoding="utf-8").lower(), f


def test_rth_codes_match_protocol() -> None:
    from sentinel_command.core import protocol as p

    text = (LIB / "ReturnHome.h").read_text()
    for name, code in (("IDLE", 0), ("ALIGN", 1), ("DRIVE", 2), ("ARRIVED", 3), ("ABORT_NO_FIX", 10),
                       ("ABORT_WEAK_FIX", 11), ("ABORT_NO_COMPASS", 12), ("ABORT_OBSTACLE", 13),
                       ("ABORT_SIMULATED", 14)):
        assert re.search(rf"\b{name}\s*=\s*{code}\b", text), name
    assert p.rth_name(14) == "abort:simulated nav"


def test_nav_flag_bits_match_protocol() -> None:
    from sentinel_command.core import protocol as p

    text = (LIB / "SentinelNav.h").read_text()
    for name, value in (("NAV_GPS_PRESENT", p.NAV_GPS_PRESENT), ("NAV_COMPASS_PRESENT", p.NAV_COMPASS_PRESENT),
                        ("NAV_COMPASS_CALIBRATED", p.NAV_COMPASS_CALIBRATED), ("NAV_SIMULATED", p.NAV_SIMULATED),
                        ("NAV_HOME_SET", p.NAV_HOME_SET)):
        m = re.search(rf"{name}\s*=\s*1\s*<<\s*(\d+)", text)
        assert m and 1 << int(m.group(1)) == value, name
