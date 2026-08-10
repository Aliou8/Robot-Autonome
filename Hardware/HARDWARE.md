#  Hardware Documentation

>  Looking for the software side, or the big picture? See the
> [project README](README.md) and [`SOFTWARE.md`](SOFTWARE.md).

This document details the electronics and mechanics behind RobotFeliMulot:
power supply, motor drivers, sensors, and wiring.

---

## Table of contents

1. [Objectives](#1-objectives)
2. [Microcontroller](#2-microcontroller)
3. [Power supply & voltage regulation](#3-power-supply--voltage-regulation)
4. [PWM motor drivers](#4-pwm-motor-drivers)
5. [ADXL343 accelerometer](#5-adxl343-accelerometer)
6. [YDLIDAR X2](#6-ydlidar-x2)
7. [Wiring diagram](#7-wiring-diagram)
8. [Datasheets & component sourcing](#8-datasheets--component-sourcing)
9. [Robot in action](#9-robot-in-action)

---

## 1. Objectives

The electronics were designed around five goals:

1. **STM32-based system design** — a single microcontroller drives the
   robot's entire behaviour.
2. **Real-time kernel** — FreeRTOS guarantees deterministic, efficient task
   scheduling across every subsystem.
3. **PWM motor control** — two DC motors, driven through dedicated PWM
   drivers, for precise speed and direction control.
4. **Shock detection** — an ADXL343 accelerometer detects collisions with
   other robots.
5. **Robot/obstacle detection** — a YDLIDAR X4 scans the environment to
   locate other robots in real time.

![Robot overview](https://github.com/user-attachments/assets/2dcd4a35-5686-407a-b2e8-3e63c8a9c359)

---

## 2. Microcontroller

The entire system is orchestrated by an **STM32**, flashed and debugged via
SWD/ST-Link.

- **Model:** STM32G431CBU6 (Arm Cortex-M4F, 128 KB flash, 32 KB RAM)
- **Role:** motor control, communication with the accelerometer and LIDAR,
  real-time data processing.
- **Peripherals used:** PWM for motor control, I2C for the accelerometer,
  UART for both the LIDAR and PC communication.

![STM32](https://github.com/user-attachments/assets/6d9773a8-f08b-49c5-a691-985c06e0decb)

---

## 3. Power supply & voltage regulation

The robot runs on a **NiMH 7.2V 1.3Ah** battery pack. This voltage is then
stepped down to power every subsystem:

| Regulator | Output | Powers |
|---|---|---|
| BU33SD5WG-TR | 3.3V | STM32, accelerometer, motor position sensors |
| MP1475S | 5V | LIDAR |

![Power supply](https://github.com/user-attachments/assets/5129a2ce-9d91-417d-b867-39c3dd2bb6f5)

---

## 4. PWM motor drivers

The robot rides on **two DC motors**, each driven by its own PWM motor
driver. Each driver receives PWM signals from the STM32 to control speed
and direction.

- **Driver model:** ZXBM5210-SP-13
- **Role:** drive each motor forward or backward via PWM.
- **Control scheme:** dedicated Forward/Reverse PWM signals set the
  direction, while the duty cycle sets the speed.

![Motor drivers](https://github.com/user-attachments/assets/0cda02bc-fccc-41bd-a066-0c950e37ea76)

---

## 5. ADXL343 accelerometer

The **ADXL343** accelerometer detects collisions between robots. It measures
acceleration on all three axes and picks up the sharp spikes characteristic
of an impact.

- **Communication:** I2C, streaming acceleration data to the STM32.
- **Role:** detect impacts or shocks and trigger a fast reaction from the
  robot (e.g. change direction or switch behaviour mode).

![ADXL343](https://github.com/user-attachments/assets/9bfa07b8-3d74-4790-9a44-6277851f2bb4)

---

## 6. YDLIDAR X2

The **YDLIDAR X2** scans the robot's surroundings to locate other robots and
obstacles.

- **Sensor type:** laser-scanning LIDAR.
- **Range:** up to 12 meters.
- **Communication:** UART, streaming measurement frames.
- **Protocol:** serial link with a dedicated frame format (`0x55AA` header).
- **Resolution:** 0.25 mm on distance (raw value divided by 4), 1/64°
  (0.015625°) on angle.

---

## 7. Wiring diagram

![Wiring diagram 1](https://github.com/user-attachments/assets/3b9caab8-d71d-4af7-be6f-68d475668fa8)
![Wiring diagram 2](https://github.com/user-attachments/assets/5d58a721-86af-481f-8afd-4aa44524a779)

---

## 8. Datasheets & component sourcing

 [Component list & datasheets](https://1drv.ms/x/s!AjphXEW6glNckYErezblGW1QHlP9SQ)

---

## 9. Robot in action

https://github.com/user-attachments/assets/f6af12cb-7911-474c-adf0-7a1f33a06a41

https://github.com/user-attachments/assets/32c66e7f-6e20-4e83-ad37-8ae89d0b7e4e

---

<p align="center">Built with 🔧, ☕, and a healthy dose of trial and error.</p>
