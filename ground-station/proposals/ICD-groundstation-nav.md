# ICD proposal: navigation fields in telemetry (ground station)

Status: **proposal, not frozen**. Nov 30, 2026 · Sentinel Command (ground station) · against ICD v0.3 section 7.
Implemented in `sentinel_command/core/protocol.py` (marked `# PROPOSED (ICD)`) and in the fake vehicle, so
it can be tried end to end before the firmware exists.

## Why

ICD v0.3 telemetry already carries `lat`, `lon` (i32, 1e-7 deg), `fix` (u8), `sats` (u8) and
`heading_cdeg` (u16). That is not enough for the operator to judge whether a return-home is safe,
or to see what the vehicle is doing during one:

- no fix-quality number (HDOP), so the "weak fix" check cannot run on the laptop;
- no way to say "compass missing" or "not calibrated" apart from a 0° heading, which is a valid heading;
- no home point, so the app cannot draw home or the distance to it;
- no return-home state, so the app cannot show align / drive / arrived / why it aborted;
- **no flag for simulated data**. A simulated position must never be mistaken for a real one.

## Changes

1. `heading_cdeg` (u16): **0xFFFF = invalid** (compass missing, not calibrated badly enough to use, or not read
   yet). No size change. Valid range stays 0..35999.
2. Five fields **appended after `fault_flags`**, before the CRC. Every existing field keeps its offset.

| Field | Type | Meaning |
| --- | --- | --- |
| `hdop_x10` | u8 | HDOP × 10, **255 = unknown** |
| `nav_flags` | u8 | bit0 `gps_present`, bit1 `compass_present`, bit2 `compass_calibrated`, bit3 **`nav_simulated`**, bit4 `home_set` |
| `home_lat` | i32 | home latitude, 1e-7 deg; 0 when not set |
| `home_lon` | i32 | home longitude, 1e-7 deg; 0 when not set |
| `rth_state` | u8 | 0 idle, 1 align, 2 drive, 3 arrived, 10+ abort: 10 no fix, 11 weak fix, 12 no compass, 13 obstacle, 14 simulated-nav refused |

Telemetry grows from **48 to 59 bytes** (including the CRC). Telemetry magic unchanged (it is itself still a proposal).

Struct (little-endian, CRC excluded): `<HHBHHHH` + `hhh`×3 + `iiBBHBH` + **`BBiiB`**.

## One source of truth for "GPS / compass missing"

`fault_flags` bits 10 (GPS missing) and 11 (compass missing) are **derived** from `nav_flags`
(`nav_fault_bits()` in `protocol.py`; the firmware should use one function the same way):

```
FAULT_GPS_MISSING     = !(nav_flags & gps_present)
FAULT_COMPASS_MISSING = !(nav_flags & compass_present)
```

## Semantics the firmware must keep

- `nav_simulated` is set **only** by the simulator build (`-DNAV_SIM`, Wokwi) or the fake vehicle.
  The real firmware never falls back to simulated data silently. A missing module means
  `gps_present = 0` / `compass_present = 0`, not fake data.
- The ground station shows a permanent "SIMULATED NAV" chip while the bit is set; it cannot be hidden.
- Return-home runs **on the vehicle**, only on command (control `mode = 2`), and only while the control
  stream keeps arriving. **Lost link still means stop and hold** (ICD section 8).
  - Decisions log section 13 proposed return-home on lost link. That conflicts with the safety table and is
    **not** implemented. Open decision for the lead.
- The firmware refuses `mode = 2` while `nav_simulated` is set (`rth_state = 14`) unless built with
  `NAV_SIM_ALLOW_RTH` (Wokwi only). The fake vehicle allows it.
- Sonar / lidar obstacle stops override return-home (`rth_state = 13`).
- Home: the `set home` flag (control flags bit1) stores the **mean of the last 3 fixes**. If no home is set,
  the first good fix becomes home (decisions log section 13).
- Return-home parameters (`RTH_*`) are identical in `sentinel_command/settings.py`,
  `sim/return_home.py` and `firmware/lib/SentinelNav/nav_config.h`; a test checks this.

## Questions for the lead

1. Accept appending (keeps offsets) or re-order the GPS block together?
2. Is u8 HDOP × 10 (max 25.4) enough? NEO-6M reports up to 99.99 when there is no fix; we clamp to 254, 255 = unknown.
3. Return-home on lost link: keep "stop and hold" (this proposal) or change ICD section 8?
