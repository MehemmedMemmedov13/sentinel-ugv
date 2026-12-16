# Hardware

The parts that arrived differ from the parts the CAD model and firmware were first planned around.
This page records the received set and what has to change.

## Received parts

| Part | Qty | Use |
| --- | --- | --- |
| ESP32-WROOM DevKit | 1 | Main controller (an ESP32-S3 was planned) |
| ESP32-CAM | 1 | Video stream only |
| HC-SR04 ultrasonic sensor | 4 | Obstacle detection; echo lines need a divider to 3.3 V |
| NEO-6M GPS | 1 | Position |
| MPU-6050 | 1 | Turn rate and tilt; it cannot replace a compass |
| TB6612FNG motor driver | 1 | Two motors in parallel per channel |
| Yellow TT wheels | 4 | Still to confirm whether the motors are included |
| MG996R servo | 1 | Rear door |
| Li-ion cell, 2600 mAh | 2 | 2S pack, 7.4 V nominal |
| 2S 5 A BMS, XL4005 step-down converter | 1 each | Protection and the 5 V rail |
| Arduino Uno | 1 | USB-serial adapter for flashing the ESP32-CAM |

## Proposed pin map (ESP32-WROOM)

Not tested on hardware. The battery input is on ADC1 because ADC2 does not work while Wi-Fi is on.

| Function | GPIO |
| --- | --- |
| I2C SDA / SCL | 21 / 22 |
| GPS RX / TX (ESP32 side) | 16 / 17 |
| Motor driver STBY (10 kΩ pull-down) | 4 |
| Left motors PWMA, AIN1, AIN2 | 25, 26, 27 |
| Right motors PWMB, BIN1, BIN2 | 33, 13, 14 |
| Door servo | 18 |
| Sonar TRIG 1-4 | 19, 23, 5, 2 |
| Sonar ECHO 1-4 | 34, 36, 39, 32 |
| Battery voltage (100k / 47k divider) | 35 |

## Known gaps

- **No compass.** Return-home needs an absolute heading, so it stays simulation-only until a GY-271 is added.
- **No radar or lidar.** The radar is still planned; the TF-Luna lidar was dropped. A small time-of-flight
  sensor on a rotating scan mount is planned instead.
- **Firmware target.** The navigation bench sketch still uses ESP32-S3 pins and must move to the WROOM board.
- **CAD.** The model needs an MG996R mount, one motor driver, one battery holder and new sonar positions.
- **Power.** Motors and servo stalling together could trip the 5 A BMS, so the vehicle must not drive while the door moves.
