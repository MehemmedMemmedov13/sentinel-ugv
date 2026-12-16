# nav_bench: GPS + compass bench test

**Untested on hardware**: the GY-NEO6MV2 and GY-271 are not on the bench yet. The app side is
tested against simulation and against recorded NMEA through `serial:loop://`.

`nav_bench` turns the ESP32-S3 into a USB bridge: it passes every GPS NMEA line to USB and adds
a `$PSNHDG` compass sentence at 10 Hz. Sentinel Command reads that directly with
`NAV_SOURCE = serial:COMx@115200`. **No USB-UART adapter is needed.**

## When the modules arrive (checklist)

1. **Wire** (pins are *proposed* in `firmware/lib/SentinelNav/nav_config.h`; Electronics confirms in ICD section 5):

   | Module | Module pin | ESP32-S3 |
   | --- | --- | --- |
   | GY-NEO6MV2 (GPS) | TX | GPIO 18 (RX) |
   | | RX | GPIO 17 (TX) |
   | | VCC | **5 V** |
   | | GND | GND |
   | GY-271 (compass) | SDA | GPIO 8 |
   | | SCL | GPIO 9 |
   | | VCC | **3.3 V** |
   | | GND | GND |

   Mount the compass with its **X arrow pointing to the robot's front** (ICD section 6), level, and
   at least 10 cm from the motors and battery wires.
2. **Flash `nav_bench`** with the Arduino IDE (steps below): board **ESP32S3 Dev Module**,
   *USB CDC On Boot: Enabled*. Install the **TinyGPSPlus** library first.
3. **Open the serial monitor** at 115200. Check that the I2C scan names the compass chip
   (`0x0D QMC5883L (compass)` or `0x1E HMC5883L (compass)`) and that `GPS talking at 9600` appears.
   - `0x2C unsupported compass (QMC5883P?)` means a newer GY-271 clone with a different chip; it is
     reported, not guessed. Tell the team.
   - `no GPS data` means check that GPS **TX goes to GPIO 18**, and that the GPS has 5 V.
4. **Go outside under open sky** and wait for a fix: 30 s to a few minutes on a cold start. The GGA lines
   fill in (`$GPGGA,...,1,07,...`).
5. **Calibrate**: type `c`, turn the robot slowly through **two full turns** (level), then type `s`.
   Check the axis map: facing **north** reads about **0°**, facing **east** about **90°**
   (`$PSNHDG,<heading>,...`). If not, fix `NAV_AXIS_*` / `NAV_SIGN_*` in `nav_config.h` and re-flash.
   Set the declination with `d 6.0` (Baku about +6° E; check NOAA).
6. **Close the serial monitor** (it holds the COM port) and in Sentinel Command set
   *Settings → Nav source* to `serial:COMx@115200` → **Apply**. The robot appears on the map, and its
   arrow follows the robot as you turn it. Use *Set local home* to mark home.

A bare NEO-6M on any USB-UART adapter also works for GPS only: `serial:COMx@9600`.

## Flashing (Arduino IDE 2.x)

1. *File → Preferences → Additional boards manager URLs*:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`, then in *Boards Manager*
   install **esp32 by Espressif Systems** (3.x).
2. *Library Manager*: install **TinyGPSPlus** (Mikal Hart).
3. Install the Sentinel library: copy (or symlink) `firmware/lib/SentinelNav` into your sketchbook's
   `libraries` folder (`Documents\Arduino\libraries\SentinelNav`).
4. Open `firmware/nav_bench/nav_bench.ino`. *Tools*: Board **ESP32S3 Dev Module**, *USB CDC On Boot*
   **Enabled**, Port = the ESP32-S3's USB port.
5. Upload. If it does not connect, hold **BOOT**, press **RST**, release **BOOT**, and upload again.

With `arduino-cli`:

```
arduino-cli compile --fqbn esp32:esp32:esp32s3 --library firmware/lib/SentinelNav firmware/nav_bench
arduino-cli compile --fqbn esp32:esp32:esp32s3 --library firmware/lib/SentinelNav --build-property "build.extra_flags=-DNAV_SIM" firmware/nav_bench
```

## Console

| Key | Action |
| --- | --- |
| `c` | start calibration; min/max print live every 0.5 s |
| `s` | stop calibration, save offsets/scales + declination to NVS (`Preferences`, namespace `nav`) |
| `r` | reset calibration |
| `d <deg>` | set declination (true = magnetic + declination) |
| `i` | re-scan I2C |
| `h` | help |

Every reply starts with `#`; the app's NMEA parser ignores those lines.

## Limits (by design, for now)

- **No tilt compensation** (no IMU): the heading drifts when the robot is on a slope.
- Hard-iron offsets + simple per-axis scale only; recalibrate after moving the compass or the battery.
- The NEO-6M keeps its configuration only in battery-backed RAM, so the library re-sends it on every boot.
  At 5 Hz the default sentences do not fit 9600 baud: GSV/GLL/VTG/GSA are switched off and the baud is
  raised to 38400 (`Ubx.cpp`, checksums computed in code).
