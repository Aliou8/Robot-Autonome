# RobotFeliMulot — Autonomous Cat & Mouse Robot

[![MCU](https://img.shields.io/badge/MCU-STM32G431CBU6-03234B?logo=stmicroelectronics&logoColor=white)]()
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-orange)]()
[![Sensors](https://img.shields.io/badge/sensors-LIDAR%20%2B%20IMU-blueviolet)]()
[![Docs](https://img.shields.io/badge/docs-Doxygen-2C4AA8)]()
[![Version](https://img.shields.io/badge/firmware-1.0.0-blue)]()

> A small autonomous robot that hunts, dodges, and reacts in real time —
> an STM32 microcontroller and a real-time kernel driving a LIDAR, an
> accelerometer, whisker bumpers and a differential PWM drive.

![Robot overview](https://github.com/user-attachments/assets/2dcd4a35-5686-407a-b2e8-3e63c8a9c359)

## What is this?

RobotFeliMulot is an autonomous robot built around an **STM32G431**
microcontroller running **FreeRTOS**. It operates in two behaviour modes:

- **Cat mode** — hunts down other robots.
- **Mouse mode** — flees and evades detection.

A 2D LIDAR maps its surroundings, an accelerometer detects collisions, dual
whisker bumpers catch obstacles the LIDAR misses, and a mutex-protected,
differential PWM drive turns all of that into motion — all coordinated by a
real-time task scheduler.

## Documentation

This README is the front door. For the full picture, head to whichever side
of the project you're interested in:

| | |
|---|---|
| **[`HARDWARE.md`](Hardware/HARDWARE.md)** | Electronics: microcontroller, power supply, motor drivers, sensors, wiring diagrams, datasheets, and demo videos. |
| **[`SOFTWARE.md`](Software/SOFTWARE.md)** | Firmware: architecture, build instructions, coding standard, error handling, concurrency model, and Doxygen setup. |
| **[`CHANGELOG.md`](CHANGELOG.md)** | Notable changes to the firmware, by version. |

Full API-level documentation (every driver function, struct and constant) is
generated with [Doxygen](https://www.doxygen.nl/) — see the *Generating the
documentation* section of `SOFTWARE.md`.

## Quick look

https://github.com/user-attachments/assets/f6af12cb-7911-474c-adf0-7a1f33a06a41

## Author

Aliou LY

## License

Vendor code (STM32 HAL, CMSIS, FreeRTOS) is distributed under
STMicroelectronics' / FreeRTOS' respective licenses. The application-level
code is provided as-is for educational purposes. See `SOFTWARE.md` for
details.

---

<p align="center">Built with 🔧, ☕, and a healthy dose of trial and error.</p>
