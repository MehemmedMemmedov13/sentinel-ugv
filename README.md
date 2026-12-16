# Sentinel: tabletop unmanned ground vehicle

A small four-wheel robot and its desktop ground station. It is the first physical prototype of a
low, remotely driven vehicle for **casualty evacuation and supply transport**: an open bay runs the
length of the body, with a drop ramp at the rear, so a casualty or cargo can be loaded without
anyone standing up.

University project by Mahammad Mammadov. **In progress:** the ground station and simulator work,
the chassis is modelled, and the vehicle itself is not assembled yet.

![Sentinel chassis render](docs/images/chassis.png)

## Status (December 2026)

| Part | State |
| --- | --- |
| Ground station app (Python, PySide6) | Working against the simulator, 180 automated tests |
| Fake vehicle and fake ESP32-CAM | Working: packet loss, delay, low battery, GPS dropouts, stream drops |
| Object detection (YOLO26, TensorRT) | Working on the laptop, 11.7 ms p95 per inference on an RTX 3060 Laptop |
| Navigation and return-home logic | Working in simulation |
| ESP32-CAM stream, GPS and compass firmware | Written, **not yet tested on hardware** |
| Main vehicle firmware (motors, door, failsafes) | Not written yet |
| Chassis CAD | Modelled; needs changes for the parts that arrived, not printed yet |

## Ground station

![Monitor window](docs/images/monitor.png)

*The app connected to the fake vehicle. The camera tile shows the built-in test pattern, and
simulated navigation data is always labelled.*

- **Safety first.** Every outgoing packet passes through one gate. It enforces a dead-man control,
  explicit "take control", a watchdog on the UI itself, and a stop when the link drops.
- **Custom UDP protocol** with sequence numbers and CRC16: 30 Hz control, which doubles as the
  heartbeat, and 10 Hz telemetry.
- **Camera pipeline** that always processes the newest frame, keeps boxes in sync with their
  picture, and reconnects by itself. Detections only inform the operator; they never drive the vehicle.
- **Navigation tile** with a metric map, home point, and return-home state.
- **Block system:** each subsystem is one folder, so a sensor can be added without touching the core.

## Try it without hardware

Needs Python 3.11 or newer.

```
cd ground-station
python -m venv .venv
.venv\Scripts\activate            # Linux: source .venv/bin/activate
pip install -e .[dev]

python -m sentinel_command.sim    # terminal 1: the fake vehicle
python -m sentinel_command        # terminal 2: the app
pytest                            # the tests
```

In the Controls window press **Take control**, then **Manual**, and hold **W/A/S/D**. Space stops everything.
The [ground station README](ground-station/README.md) covers YOLO setup, camera and GPS sources, and simulator options.

## How it fits together

```mermaid
flowchart LR
  subgraph Laptop
    APP[Sentinel Command<br/>UI, safety gate, YOLO]
  end
  subgraph Vehicle
    MCU[Main ESP32<br/>motors, door, sensors, failsafes]
    CAM[ESP32-CAM<br/>video only]
  end
  APP -- "UDP control, 30 Hz" --> MCU
  MCU -- "UDP telemetry, 10 Hz" --> APP
  CAM -- "MJPEG over HTTP" --> APP
```

This is the target design. Until the vehicle is built, the simulator stands in for both boards.
Hard stops belong on the vehicle, so they do not depend on the laptop, Wi-Fi or YOLO.

## Repository

| Folder | Contents |
| --- | --- |
| [`ground-station/`](ground-station) | Desktop app, simulator, tests, and the ESP32 firmware so far |
| [`cad/`](cad) | Blender Python scripts that generate the chassis |
| [`docs/design.md`](docs/design.md) | Vehicle layout, main decisions and their reasons |
| [`docs/interface.md`](docs/interface.md) | Network messages and safety behaviour |
| [`docs/hardware.md`](docs/hardware.md) | Parts, pin map and known gaps |

## Next

1. Fit the chassis to the received parts and print it.
2. Write the main vehicle firmware against the interface document.
3. Bench-test the link, failsafes and camera, then drive.

## Notes

- Ultralytics YOLO models are AGPL-3.0. They are downloaded separately and are not included here.
- Copy `secrets.example.h` to `secrets.h` for Wi-Fi details. That file is git-ignored.
