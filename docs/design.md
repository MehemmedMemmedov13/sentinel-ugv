# Design

## Goal

A low, cheap, remotely driven vehicle that carries a casualty or supplies. The tabletop prototype
tests the layout, the control link and the failsafes at small scale. A person always supervises it.

## Layout

![Chassis with covers removed](images/chassis-open.png)

Dimensions are in millimetres and describe the CAD model.

| Item | Value |
| --- | --- |
| Overall size | 210 wide x 366 long x 86 tall |
| Ground clearance | 10 |
| Bay | 94 wide x about 309 long x 42 high |
| Wheels | Four, 65 diameter, each with its own TT gear motor |
| Wheelbase / track | 254 / 184 |
| Estimated mass | About 1.2 kg, 51 % on the front axle |

- **Front:** one block holds both boards and all forward sensors, so wiring stays short.
- **Sides:** battery, motor drivers and power conversion sit in pods beside the bay.
- **Middle:** the bay stays clear from the bulkhead to the rear door.
- **Rear:** a servo-driven drop ramp.
- **Roof:** a removable bay cover carries the GPS and compass, away from the motors.

## Main decisions

| Decision | Reason |
| --- | --- |
| Four driven wheels with skid steering, not eight wheels | Fewer parts and a lower body |
| Brain at the front, power at the sides and rear | Clear sensor view, balanced weight, free bay |
| Two microcontrollers: one for control, one for video | Video load cannot disturb the motors or failsafes |
| YOLO on the laptop | The ESP32 boards are too small for it, and nothing safety-related depends on it |
| Custom UDP link, no ROS on the vehicle | There is no onboard Linux computer, and two simple streams are enough |
| Simulator before hardware | The app, link and return-home logic could be tested before any parts arrived |

## Open problems

- The linkage between the door servo and the ramp is not designed.
- The wheelbase is long for the track width, so skid steering will scrub the tyres. This needs an early turning test.
- The bay cover is 270 mm long and must be split to fit a 220 mm printer bed.
- The compass sits 65 mm from the battery, closer than the 80-100 mm target. Calibration should remove most of the offset.
- The model still uses the originally requested parts. See [hardware.md](hardware.md).
