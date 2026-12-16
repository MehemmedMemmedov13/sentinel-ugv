# Sentinel Command

Desktop ground station for the Sentinel tabletop UGV. Python 3.11+, PySide6.
Two windows, the safety core, a live UDP link to the vehicle (or the fake
vehicle), a live camera block with YOLO26 object detection, and a GPS and
compass navigation block. Radar, sonar and lidar are a placeholder block.

## Install

```
python -m venv .venv
.venv\Scripts\activate          # Linux: source .venv/bin/activate
pip install -e .[dev]
```

### Camera + YOLO (`vision` extra)

The app runs without this; the camera tile then shows video only (or an alert
if OpenCV is missing). For YOLO on the GPU:

1. **CUDA PyTorch first**, from the pytorch.org index (pip's default torch is CPU-only):
   ```
   pip install torch torchvision --index-url https://download.pytorch.org/whl/cu130
   python -c "import torch; print(torch.cuda.is_available())"     # must print True
   ```
   (cu130 needs an NVIDIA driver for CUDA 13; use cu128 with older drivers.)
2. **Then the extra**: `pip install -e .[dev,vision]`
   (TensorRT 11 engine export also needs NVIDIA ModelOpt; Ultralytics tries to
   install it itself, or: `pip install "nvidia-modelopt[onnx]>=0.44"` with torch kept as is.)
3. **Pick the model once on this laptop**: `python tools/pick_model.py`
   It exports YOLO26 x → l → m to TensorRT FP16, times 200 runs each, and writes
   `models/choice.json` with the most accurate model whose p95 is ≤ 25 ms.
   `--force` re-exports, `--budget 30` changes the budget, `--all` benchmarks every
   candidate, `--pt` skips TensorRT.
   Without `choice.json` the app falls back to a local model, and without CUDA to
   `yolo26s` on the CPU (with a "YOLO on CPU" alert).

### Camera sources (Settings page → Camera source → Apply)

| Source | Use |
| --- | --- |
| `webcam:0` | laptop webcam: the default until the ESP32-CAM arrives |
| `esp32cam:<ip>` | the ESP32-CAM: MJPEG from `http://<ip>:81/stream` |
| `esp32cam:127.0.0.1` | the fake ESP32-CAM (below) |
| `file:<path>` | a video file, looped |
| `pattern` | built-in moving test image |

**Test with the webcam**: start the app; the Live page shows the webcam with
YOLO boxes, and the Controls window's *Camera, YOLO* section shows
`cam fps · yolo fps · ms · model`, YOLO on/off, show boxes and the confidence slider.

**Switch to the ESP32-CAM** (see `firmware/esp32cam_stream/README.md`): flash it,
read its IP from the serial monitor, set the source to `esp32cam:<ip>`, Apply.

**Fake ESP32-CAM** (same HTTP/MJPEG format as the board):
```
python -m sentinel_command.sim.fake_camera --source pattern     # or webcam:0, file:<path>
python -m sentinel_command.sim.fake_camera --drop-after 10      # drop every 10 s: tests reconnect
```

Detections are advisory only: the camera block raises chips ("Person ahead",
"Camera lost", "YOLO off: ...", "YOLO on CPU") and never sends drive, mode or
door commands. Licence: Ultralytics models are AGPL-3.0; check before any
non-university use.

## Run

Two terminals:

```
python -m sentinel_command.sim                 # the fake vehicle (prints one status line per second)
python -m sentinel_command                     # the app
```

Fake vehicle options, to test the app's warnings without hardware:

| Option | Effect |
| --- | --- |
| `--loss 0.2` | drop 20 % of packets (both directions) |
| `--latency 80` | 80 ms one-way delay (both directions) |
| `--battery 7.1` | start voltage (low below 7.0 V under load or after ~100 s idle, critical below 6.4 V) |

To drive: in the Controls window press **Take control**, then **Manual**, then
hold **W/A/S/D** with the Controls window focused. Release = stop.
**Space** (either window) or any red button = All stop.

For the real ESP32-S3, enter its IP on the Settings page and press
*Save and reconnect*. Nothing else changes.

## Navigation (GPS + compass)

The **GPS, navigation** tile (Live page, bottom right) is a local metric map: north-up grid centred on
home (1/2/5/10/20/50 m per division), home + 3 m arrival circle, robot arrow along the compass heading,
accuracy circle, trail, dashed line to home with distance and bearing. Mouse wheel zooms, double-click
recentres, *Heading-up map* in the Controls window rotates it. No map tiles, no internet.

The Controls window's **GPS, navigation** section has the status line
(`fix 3D · 8 sats · HDOP 1.2 · 3.0 m · hdg 87° · home 12.4 m @ 214°`) and the only two nav commands:
**Set home** and **Return home**. Both need a click and a confirmation. Return home is enabled only
with a good fix (≥ 5 sats, HDOP ≤ 4), a valid calibrated compass and a home. Return-home runs **on the
vehicle**; the app requests it (mode 2) and shows its state. Stop / Manual / Space cancel it at once,
and a lost link means stop and hold.

### Nav sources (Settings page → Nav source → Apply)

| Source | Use |
| --- | --- |
| `vehicle` | **default**: GPS/compass fields of vehicle telemetry, from the real ESP32-S3 or the fake vehicle |
| `serial:COM5@115200` | bench test: GPS + compass on the ESP32-S3 running `firmware/nav_bench` (a bare NEO-6M on a USB-UART also works at `@9600`, GPS only) |
| `replay:logs/nav/<file>.csv` | play a recorded run at its original timing, looped (`.nmea` works too) |

Every live session is recorded to `logs/nav/<date_time>.csv` (+ raw `.nmea` for serial sources).
Serial/replay have no vehicle home: *Set local home* stores one in the app (nothing is sent).

**Simulated data is always labelled**: while the data comes from a simulator, a permanent amber
**SIMULATED NAV** chip is shown; it cannot be hidden.

### Fake vehicle nav flags

```
python -m sentinel_command.sim --start-offset 20,-10      # open field, 22 m from home: try Return home
```

| Option | Effect |
| --- | --- |
| `--home LAT,LON` | GPS reference / preset home (default `SIM_HOME`, Baku) |
| `--start-offset E,N` | start E,N metres from home in an open field (without it: the 6 × 3.2 m room, first good fix becomes home) |
| `--gps-hz 1\|5` | GPS rate |
| `--gps-cep 2.5` | GPS accuracy (CEP, metres); the dot wanders slowly like a real NEO-6M |
| `--cold-start 35` | seconds without a fix at start (0 = warm) |
| `--gps-drop-at 30 --gps-drop-for 10` | GPS dropout window (return-home aborts with `abort:no fix`) |
| `--no-gps`, `--no-compass`, `--uncalibrated` | missing / uncalibrated modules |
| `--seed N` | repeatable noise |

GPS model limits: with CEP 2.5 m and a 3 m arrival circle, return-home stops within about 3 m of home
by GPS. The **true** stop point inherits the GPS error at that moment: about 96 % of simulated returns
end within 6 m, the rest up to about 8 m.

**When the GPS and compass arrive**: follow the checklist in
[`firmware/nav_bench/README.md`](firmware/nav_bench/README.md) (wire 4 + 4 pins, flash `nav_bench`,
read the I2C scan, calibrate, set the source to `serial:COMx@115200`). The firmware library is in
`firmware/lib/SentinelNav` (untested on hardware); the telemetry change is written up in
[`proposals/ICD-groundstation-nav.md`](proposals/ICD-groundstation-nav.md).

## Tests

```
pytest
```

`test_protocol.py` (ICD packing, CRC, rejects), `test_fake_vehicle.py`
(failsafe, obstacle, door, battery, without sockets), `test_safety.py` (the six
safety rules, plus a real UDP loop against the fake vehicle), `test_ui_smoke.py`
(both windows offscreen). Camera: `test_camera_sources.py` (ESP32-CAM source
against the fake ESP32-CAM, drop + reconnect), `test_detector.py` (fake model),
`test_camera_pipeline.py` (newest frame wins, frame/box sync, reconnect, stop),
`test_camera_block.py` (offscreen block: live, "Camera lost", back), `test_pick_model.py`,
`test_camera_view.py`. Nav: `test_geo.py`, `test_nmea.py`, `test_nav_model.py` (kinematics,
GPS scatter, cold start, dropouts), `test_return_home.py` (120 noisy returns, aborts, cancel),
`test_nav_sources.py` (serial via `loop://`, replay timing, recorder, alerts),
`test_nav_block.py` (the app against the fake vehicle), `test_nav_firmware_config.py`
(`nav_config.h` == `settings.py`). No GPU, ultralytics or hardware needed; OpenCV and pyserial are in `dev`.

## Layout

```
sentinel_command/
  settings.py        every port, rate and timeout
  core/              no Qt: protocol, link, state, commands, safety, events
  blocks/            one folder per subsystem + base.py (the contract) + registry.py
  ui/                app wiring, monitor window, controls window, pages, widgets
  sim/               the fake vehicle, the fake ESP32-CAM (fake_camera.py)
  blocks/camera/     sources.py, detector.py, pipeline.py (no Qt), worker.py (Qt bridge), block.py
  blocks/nav/        sources.py, model.py, recorder.py (no Qt), worker.py, map_view.py, block.py
  core/geo.py, core/nmea.py      distance/bearing, NMEA + $PSNHDG parser (no Qt)
  sim/nav_model.py, sim/return_home.py   GPS/compass error models, return-home reference
tools/pick_model.py  one-time YOLO benchmark -> models/choice.json
models/              model files (git-ignored) + choice.json
logs/nav/            recorded nav sessions (git-ignored)
proposals/           ICD change proposals for the lead
firmware/            ESP32-CAM sketch, SentinelNav library, nav_bench sketch
```

Data flows one way: `Link` (RX thread) -> `StateStore` -> UI tick (20 Hz) ->
blocks and windows. Commands go UI/blocks -> `CommandBus` -> `Safety.gate` ->
`Link` (TX thread, 30 Hz heartbeat). Nothing in the UI touches a socket.

## Safety rules (core/safety.py)

1. **All stop**: mode 0, drive 0, one packet sent immediately. Space, red buttons, closing the Controls window.
2. **Dead-man**: drive only while W/A/S/D is held *and* the Controls window is active. Release, focus loss, minimise -> 0.
3. **UI-alive watchdog**: no UI tick for 300 ms -> the link stops sending -> the vehicle's 400 ms failsafe stops it.
4. **Viewing only**: until Take control, only mode-0 heartbeat packets go out.
5. **Link lost**: no telemetry for 500 ms -> red strip, alert, drive zeroed, mode latched to Stop.
6. **On exit**: three explicit stop packets, then the socket closes.

## Add a block

1. Copy a folder in `sentinel_command/blocks/` (e.g. `scope/`) to `blocks/<name>/`.
2. In `block.py` set `key`, `title`, `status` (`"planned"` or `"live"`) and `live_slot`
   (`"main"`, `"bottom_left"`, `"bottom_right"` or `None`).
3. Fill in what you need: `live_panel()`, `page()`, `controls()`, `on_state()`, `alerts()`,
   and `start()`/`stop()` for a worker thread (results to the UI via a Qt signal only).
4. Read data from `VehicleState`; send only via `self.ctx.commands`. New telemetry
   fields go in `core/protocol.py` and `core/state.py` only.
5. Add one line to `blocks/registry.py`.
