# Interface between the laptop and the vehicle

Draft, version 0.3 plus proposed navigation fields. The reference implementation is
[`protocol.py`](../ground-station/sentinel_command/core/protocol.py). The fake vehicle uses the same
code; the main vehicle firmware will have to match it.

## Channels

| Channel | Transport | Rate |
| --- | --- | --- |
| Control, laptop to vehicle | UDP port 4210 | 30 Hz, also the heartbeat |
| Telemetry, vehicle to laptop | UDP port 4211 | 10 Hz |
| Video, ESP32-CAM to laptop | MJPEG over HTTP, port 81, `/stream` | Camera rate |

Packets are little-endian and end with CRC16-CCITT (polynomial 0x1021, initial value 0xFFFF).

## Control packet

| Field | Type | Meaning |
| --- | --- | --- |
| `magic` | u16 | 0x5345 |
| `seq` | u16 | Sequence number |
| `mode` | u8 | 0 stop, 1 manual, 2 return home |
| `left`, `right` | i16 | Drive, -1000 to 1000 |
| `door` | u8 | 0 hold, 1 open, 2 close |
| `flags` | u8 | Bit 0 take control, bit 1 set home |
| `crc` | u16 | |

## Telemetry packet (59 bytes)

| Field | Type | Meaning |
| --- | --- | --- |
| `magic` | u16 | 0x5354 |
| `seq` | u16 | Sequence number |
| `mode` | u8 | Current mode |
| `battery_mv` | u16 | Pack voltage |
| `sonar_left_mm`, `sonar_right_mm` | u16 | 0 means no echo |
| `lidar_mm` | u16 | Reserved; no lidar is fitted |
| `radar` | 3 x (i16, i16, i16) | x mm, y mm, speed cm/s; not fitted yet |
| `lat`, `lon` | i32 | 1e-7 degrees |
| `fix`, `sats` | u8 | GPS fix and satellite count |
| `heading_cdeg` | u16 | 0.01 degrees; 0xFFFF means invalid |
| `door_state` | u8 | 0 closed, 1 opening, 2 open, 3 closing, 255 unknown |
| `fault_flags` | u16 | Battery, obstacle, link and missing-sensor bits |
| `hdop_x10` | u8 | GPS quality; 255 means unknown |
| `nav_flags` | u8 | GPS, compass, calibration, **simulated data**, home set |
| `home_lat`, `home_lon` | i32 | Home position |
| `rth_state` | u8 | Return-home state, or the reason it aborted |
| `crc` | u16 | |

## Required safety behaviour

| Condition | Behaviour |
| --- | --- |
| No valid control packet for 400 ms | Vehicle stops its motors |
| Reset or watchdog | Motors stay off until a fresh control stream arrives |
| Obstacle within the stop distance | Motion in that direction is blocked |
| Reversing, or door open | Speed limited (30 % proposed) |
| Battery below 7.0 V | Warning |
| Battery below 6.4 V | Motors stop |
| Link lost during return home | Stop and hold |

The laptop adds its own rules on top, listed in the
[ground station README](../ground-station/README.md#safety-rules-coresafetypy). The vehicle must not rely on them.
