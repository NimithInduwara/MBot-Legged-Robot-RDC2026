# MBot: Legged Competition Robot

An eight-legged robot built for the EN2533 Robotics Design Competition module at the University of Moratuwa. It walks on Klann-linkage legs, follows lines, maps a grid, finds a coloured ball and picks it up.

![MBot v2](images/mbot-v2.jpg)

This repository covers MBot v2, the second version of the robot.

## Features

- **Legged drive:** eight legs driven by two worm gear motors
- **Line following:** 8-channel analog IR array with PD control and gyro damping
- **Grid navigation:** junction detection, gyro-held turns and mapping of a 5 × 5 point grid
- **Ball handling:** ToF detection, two-servo gripper and colour sensing
- **Standalone operation:** calibration and run modes from one button and a status LED

## MBot v1

![MBot v1](images/mbot-v1.jpg)

The first version was also an eight-legged robot, with four legs per side on a Theo Jansen mechanism and an ESP32 controller. It turned out too wide, so we rebuilt it as the narrower v2.

## Repository layout

| Path | Contents |
|---|---|
| [`firmware/`](firmware/) | Arduino sketches for the ESP32 |
| [`docs/hardware.md`](docs/hardware.md) | Components and dimensions |
| [`docs/wiring.md`](docs/wiring.md) | Pin map and power wiring |
| `images/` | Photos |

## Getting started

1. Install the Arduino IDE and the ESP32 board package (core 3.3.8).
2. Install the Pololu **VL53L0X** library.
3. Open a sketch from `firmware/`, select the ESP32 board and upload.
4. Switch the battery on **before** the ESP32 boots, or the I²C sensors will not be found.
5. Calibrate the IR array and gyro before a run.

Calibration values and tuned settings are specific to this robot. Recalibrate on your own hardware.

## Credits

The v2 leg parts come from a 3D-printed Theo Jansen octopod design on PCBWay, with its base plate removed and the motor shaft hole modified. The gripper arm was built by a teammate.
