# Wi-Fi RC Rover

![ESP32](https://img.shields.io/badge/-ESP32-2b2b2b?style=flat-square) ![C++](https://img.shields.io/badge/-C++-2b2b2b?style=flat-square)

Earlier version of the Wi-Fi rover + robotic arm controller. Development continues in [mobile-manipulator](https://github.com/mubinzz/Mobile-Manipulator).


## Features
- ESP32 access point with browser control page
- 4WD drive via L298N
- Robotic arm servos through a PCA9685

## Hardware
| Part | Details |
|---|---|
| Controller | ESP32 |
| Drivers | L298N, PCA9685 |

## Repository layout
| File | Purpose |
|---|---|
| `rover_wifi_control.ino` | Firmware |

## Build & upload
1. Open the `.ino` file in the Arduino IDE (or PlatformIO).
2. Install the board package for your controller and these libraries: **Adafruit PWM Servo Driver**.
3. Check the pin definitions at the top of the sketch against your wiring.
4. Select the board and port, then upload.

---
Built by [Muhammod Mubin](https://github.com/mubinzz) · Mechatronics Engineering, KUET
