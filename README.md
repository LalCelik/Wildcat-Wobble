# Wildcat Wobble

Wildcat Wobble is a two-wheeled, self-balancing robot developed for Northwestern University's CE 346: Embedded Systems course. The robot uses onboard sensors and feedback control to maintain its balance while interacting with its environment through animated facial expressions.

## Demo


https://github.com/user-attachments/assets/d0d7aec5-bbce-4558-8dec-51456895e524


## Overview

Wildcat Wobble continuously measures its orientation, angular velocity, and wheel rotation to maintain an upright position. The robot also measures ambient light intensity and adjusts its facial expressions in response to its surroundings.

The project is implemented in C using the BBC micro:bit V2 and custom embedded hardware drivers.

## Hardware

| Component | Purpose |
|---|---|
| BBC micro:bit V2 (nRF52833) | Primary microcontroller |
| MPU-6050 IMU | Acceleration and angular velocity measurements |
| DRV8833 Dual H-Bridge Motor Driver | Bidirectional motor control |
| Pololu 50:1 6V DC Gearmotors (×2) | Robot actuation |
| Pololu 12 CPR Quadrature Encoders (×2) | Wheel position and velocity measurements |
| BH1750 Ambient Light Sensor | Light intensity measurements |
| SparkFun Qwiic 1.3" OLED (128 × 64, SSD1306) | Animated facial expressions |
| Wheels (×2) | Robot locomotion |
| Battery Pack | Power supply |
| Chassis | Mechanical structure |

## Inputs

| Input | Function |
|---|---|
| Accelerometer | Measures acceleration and determines tilt angle |
| Gyroscope | Measures angular velocity |
| Motor encoders | Measure wheel rotation and estimate wheel velocity |
| Ambient light sensor | Measures surrounding light intensity in lux |
| micro:bit Button A | Resets encoder position, velocity estimate, and tilt estimate |
| micro:bit Button B | Performs a complete system reset |

## Outputs

| Output | Function |
|---|---|
| DC motors | Move the wheels forward or backward to maintain balance |
| OLED display | Displays facial expressions based on ambient light intensity |


The OLED display responds to three lighting conditions:

- **Normal or dark environment:** Eyes wide open.
- **Bright environment:** Eyes partially closed.
- **Very bright environment:** Eyes squeezed shut.

### Requirements

- Northwestern micro:bit development environment
- Nordic nRF5 SDK 16
- ARM GNU embedded toolchain
- GNU Make
- Python with PySerial

### Build and Flash

Connect the micro:bit V2 to your computer via USB and navigate to the project directory:

```bash
cd balance-bot
make
make flash
```

### Serial Monitoring

To view sensor measurements and controller outputs:

```bash
pyserial-miniterm /dev/ttyACM0 38400
```
