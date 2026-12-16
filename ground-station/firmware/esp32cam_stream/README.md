# ESP32-CAM stream firmware

**Untested on hardware**: the board has not arrived yet. The app side is tested
against the fake ESP32-CAM, which speaks the same protocol.

What it does: AI Thinker ESP32-CAM, OV2640 at 640×480 (VGA), JPEG quality 12,
two frame buffers in PSRAM, `CAMERA_GRAB_LATEST` (always the newest frame, no
backlog), Wi-Fi sleep off.

| URL | Port | Purpose |
| --- | --- | --- |
| `http://<ip>:81/stream` | 81 | MJPEG stream, the same format as the esp32-camera CameraWebServer example |
| `http://<ip>/control?var=framesize&val=8` | 80 | frame size (`8` = VGA in esp32-camera 2.x) |
| `http://<ip>/control?var=quality&val=12` | 80 | JPEG quality |
| `http://<ip>/status` | 80 | JSON: framesize, quality, Wi-Fi RSSI |

## When the board arrives (checklist)

1. **Flash**: copy `secrets.example.h` to `secrets.h`, enter your hotspot, then upload (steps below).
2. **Read the IP**: Serial Monitor at 115200 baud prints `Camera ready. IP: ...`.
3. **Check it in a browser**: open `http://<ip>:81/stream`; you should see live video.
4. **Point the app at it**: Settings page → Camera source `esp32cam:<ip>` → Apply.
5. **Run**: the Live page shows the ESP32-CAM with YOLO boxes.

## Flashing (Arduino IDE)

1. Arduino IDE 2.x → *File → Preferences → Additional boards manager URLs*:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
2. *Boards Manager* → install **esp32 by Espressif Systems** (3.x includes esp32-camera).
3. *Tools → Board* → **AI Thinker ESP32-CAM**. Partition scheme: *Huge APP* (or default). PSRAM: *Enabled*.
4. Plug the ESP32-CAM into the **ESP32-CAM-MB** USB board, select its COM port.
5. Upload. If it fails to connect, hold **IO0** (the MB board's left button) while pressing **RST**, then upload again.
6. Open the Serial Monitor at **115200**, press **RST** and read the IP.

`ESP32CAM_FRAMESIZE_VGA` in `sentinel_command/settings.py` is `8`, which is VGA in
esp32-camera 2.x (Arduino core 2.0.x/3.x). Older libraries used `6`. If the app's
control request sets the wrong size, check `framesize_t` in the `sensor.h` of the
library you flashed.

## Network

- Use the laptop's **Mobile Hotspot** (Windows: *Settings → Network → Mobile hotspot*),
  set its band to **2.4 GHz**. The ESP32 has no 5 GHz radio.
- Windows hotspot clients usually get `192.168.137.x`. For a fixed address set
  `USE_STATIC_IP 1` in the sketch (default `192.168.137.50`).
- Keep the board within a few metres of the laptop; check `/status` → `rssi` (better than -70 dBm).

## Power

- Use a **steady 5 V supply of at least 500 mA** (peaks around 300 mA with Wi-Fi + camera).
- Use **short, thick wires** to the 5V/GND pins. Thin or long leads drop voltage, and the
  board **brownout-resets** in a loop (`Brownout detector was triggered` on serial).
- Do not power it from the 3.3 V pin.

## Testing without the board

```powershell
.venv\Scripts\python -m sentinel_command.sim.fake_camera --source pattern
```

Then in the app set the camera source to `esp32cam:127.0.0.1`. Add `--drop-after 10`
to test reconnects.
