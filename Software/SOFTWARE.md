# Software Documentation

[![MCU](https://img.shields.io/badge/MCU-STM32G431CBUx-03234B?logo=stmicroelectronics&logoColor=white)]()
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-orange)]()
[![Docs](https://img.shields.io/badge/docs-Doxygen-2C4AA8)]()
[![Version](https://img.shields.io/badge/firmware-1.0.0-blue)]()
[![Build](https://img.shields.io/badge/build-warning--free-brightgreen)]()

> Firmware for the RobotFeliMulot cat-and-mouse robot — STM32G431 +
> FreeRTOS, driving a 2D lidar, an accelerometer-based shock sensor, dual
> whisker bumpers and a differential PWM drive.
>
> Looking for the big picture, the team, or the electronics? See the
> [project README](README.md) and [`HARDWARE.md`](HARDWARE.md).

The robot navigates its environment, reacts to physical contact and shock
events, and switches between two behaviour modes ("cat" / "mouse") on
demand. This document covers the application layer only; the firmware
applies a small, consistent embedded coding standard so the driver code
reads, tests and extends with the same confidence as the vendor code it
sits on top of.

---

## Table of contents

1. [Hardware overview](#1-hardware-overview)
2. [Repository layout](#2-repository-layout)
3. [Building the firmware](#3-building-the-firmware)
4. [Generating the documentation](#4-generating-the-documentation)
5. [Coding standard](#5-coding-standard)
6. [Error handling model](#6-error-handling-model)
7. [Concurrency model](#7-concurrency-model)
8. [Static analysis](#8-static-analysis)
9. [Versioning & changelog](#9-versioning--changelog)
10. [Known limitations & roadmap](#10-known-limitations--roadmap)
11. [License](#11-license)

---

## 1. Hardware overview

| Subsystem                          | Peripheral(s)                          | Driver file(s)                            |
|-------------------------------------|------------------------------------------|---------------------------------------------|
| Drive motors (left/right)           | TIM1 (PWM + complementary output)        | `MoteurPWM.c` / `MoteurPWM.h`               |
| Lidar (YDLIDAR X2)                  | USART3 (RX interrupt), TIM16 (spin motor PWM) | `lidar_X2_driver.c` / `lidar_X2_driver.h` |
| Accelerometer (shock/tap sensor)    | I2C1 (ADXL343), EXTI (INT2)              | `ADXL343.c` / `ADXL343.h`                   |
| Whisker bumpers                     | EXTI (CB_OUT1 / CB_OUT2)                 | `Moustache.c` / `Moustache.h`               |
| Mode button                         | EXTI (CHAT_SOURIS)                       | handled directly in `main.c`                |
| Debug console                       | UART4 (`printf` retarget)                | `main.c` (`__io_putchar`)                   |
| Heading control tick                | TIM2                                     | `main.c` (`HAL_TIM_PeriodElapsedCallback`)  |
| Status LEDs                         | GPIO (LED1/2/3)                          | `main.c`                                    |

**Target MCU:** STM32G431CBUx — Arm Cortex-M4F, 128 KB flash, 32 KB RAM.

### Behaviour summary

- On boot, the robot drives forward (`Robot_Start`).
- Hitting an obstacle on either whisker triggers a reaction — resume forward
  motion, or reverse — handled by a dedicated FreeRTOS task per whisker
  (`Moustache.c`).
- A tap detected by the ADXL343 stops the robot and toggles the behaviour
  mode between **0 = "cat"** and **1 = "mouse"**.
- The `CHAT_SOURIS` push-button also toggles the mode directly.
- The lidar continuously streams range data; frames are reassembled in the
  UART3 RX interrupt and decoded, checksum-validated, in a dedicated task
  (`lidar_X2_driver.c` + `lidarTask` in `main.c`).
- A periodic TIM2 tick wakes the `robotAngle` task, which steers the robot
  using heading commands (`Robot_setAngle`).

## 2. Repository layout

```
RobotFeliMulot/
├── Core/
│   ├── Inc/
│   │   ├── robot_common.h       Status codes, logging, assertions (custom)
│   │   ├── ADXL343.h            Accelerometer driver (custom)
│   │   ├── MoteurPWM.h          Motor / robot control (custom)
│   │   ├── Moustache.h          Whisker bumper handling (custom)
│   │   ├── lidar_X2_driver.h    Lidar driver (custom)
│   │   ├── tab.h                Canned lidar test data (custom)
│   │   └── ...                  CubeMX-generated (gpio.h, i2c.h, tim.h, ...)
│   ├── Src/                     Mirrors Inc/, .c implementation files
│   └── Startup/                 Reset vector / startup assembly
├── Drivers/
│   ├── CMSIS/                   ARM CMSIS + ST device headers (vendor)
│   └── STM32G4xx_HAL_Driver/    ST HAL/LL drivers (vendor)
├── Middlewares/
│   └── Third_Party/FreeRTOS/    FreeRTOS kernel + CMSIS-RTOS wrapper (vendor)
├── docs/                        Generated Doxygen output (see §4)
├── Doxyfile                     Doxygen configuration
├── CHANGELOG.md                 Notable changes, by version
└── README.md                    This file
```

> **On vendor code.** Everything under `Drivers/` and `Middlewares/`, plus
> the CubeMX-generated files in `Core/` (`gpio.*`, `i2c.*`, `tim.*`,
> `usart.*`, `stm32g4xx_it.*`, `stm32g4xx_hal_msp.c`, `stm32g4xx_hal_conf.h`,
> `system_stm32g4xx.c`, `syscalls.c`, `sysmem.c`, `app_freertos.c`,
> `FreeRTOSConfig.h`) is left exactly as generated by STM32CubeMX. These
> files are regenerated whenever the `.ioc` configuration changes, so the
> coding standard and error-handling conventions below apply to the
> **application layer only**: `robot_common.h`, `ADXL343.*`, `MoteurPWM.*`,
> `Moustache.*`, `lidar_X2_driver.*`, `tab.*` and `main.c`.

## 3. Building the firmware

This project follows the standard STM32CubeIDE / CubeMX layout, so it can be
opened directly:

1. Import the folder as an existing **STM32CubeIDE** project
   (`File > Import > Existing Projects into Workspace`), or point a
   regenerated `.ioc` project at this `Core` / `Drivers` / `Middlewares`
   tree.
2. Build with the IDE, or with `arm-none-eabi-gcc` using your own Makefile /
   CMake wrapper around the sources above. The application layer is
   validated against `-std=gnu11 -Wall -Wextra` with **zero warnings** —
   keep new code at that bar.
3. Flash over SWD (ST-LINK) at the target's usual debug connector.

```bash
# Quick sanity compile of a single application module, without a full
# project/link step (handy in CI before a full build is wired up):
arm-none-eabi-gcc -c -std=gnu11 -mcpu=cortex-m4 -mthumb \
  -DSTM32G431xx -DUSE_HAL_DRIVER \
  -ICore/Inc -IDrivers/CMSIS/Include \
  -IDrivers/CMSIS/Device/ST/STM32G4xx/Include \
  -IDrivers/STM32G4xx_HAL_Driver/Inc \
  -IMiddlewares/Third_Party/FreeRTOS/Source/include \
  -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS \
  -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F \
  -Wall -Wextra -o /tmp/out.o Core/Src/MoteurPWM.c
```

## 4. Generating the documentation

Every application-layer file carries full Doxygen documentation (`@brief`,
`@param`, `@retval`, `@details`, thread-safety notes, ...). To generate
browsable HTML docs:

```bash
# Debian/Ubuntu
sudo apt-get install doxygen graphviz

# From the repository root
doxygen Doxyfile
```

Output is written to `docs/html/index.html` — open it in a browser. The
`Doxyfile` is scoped to `Core/Inc`, `Core/Src` and this `README.md` (used as
the documentation's landing page); vendor code under `Drivers/` and
`Middlewares/` is excluded so the generated docs stay focused on the
project's own code.

## 5. Coding standard

The application layer follows a small, consistent set of conventions:

- **Status codes, not booleans or raw ints.** Every function that can fail
  returns a `robot_status_t` (`robot_common.h`), with `ROBOT_OK == 0` so
  `if (foo() != ROBOT_OK)` reads naturally. Boolean outcomes that are *not*
  errors (e.g. "is a lidar frame complete?") use `<stdbool.h>`'s `bool`
  instead of a bare `int`.
- **No silent NULL derefs.** Every public function validates its pointer
  parameters and returns `ROBOT_ERROR_NULL_PARAM` rather than trusting the
  caller.
- **No magic numbers in application logic.** Tunable constants (cruise
  speed, debounce delay, lock timeout, task stack sizes/priorities, ...) are
  named `#define`s grouped near the top of each file, never inlined.
- **One clear owner per shared resource.** Shared state (the `h_Robot`
  instance) is protected by an explicit mutex owned by the module that
  defines it (`MoteurPWM.c`) — see [§7](#7-concurrency-model).
- **Doxygen on every public declaration.** Headers document `@param`
  direction (`[in]` / `[out]` / `[in,out]`), `@retval` for every possible
  status code, and any blocking behaviour (`@warning` on functions that call
  `HAL_Delay`).
- **`static` by default.** Helper functions that aren't part of a module's
  public API (e.g. the I2C read/write wrappers in `ADXL343.c`) are
  file-scope `static`.
- **Vendor code stays vendor code.** Nothing outside a `USER CODE` block is
  hand-edited in files CubeMX can regenerate.

## 6. Error handling model

Two mechanisms are used, kept deliberately separate:

| Mechanism               | Used for...                                                     | Effect |
|---------------------------|-----------------------------------------------------------------|--------|
| `robot_status_t` return    | Conditions the **caller** is expected to handle: a sensor NAK on the bus, a timed-out mutex, a bad pointer from user code. | Propagated up the call stack; the caller decides — retry, log, degrade gracefully. |
| `ROBOT_ASSERT(expr)`       | Conditions that signal a **firmware bug** and must never occur in a correctly built image: a peripheral failing to initialize at boot, task creation failing on a heap sized for exactly those tasks. | Logs the failing expression, file and line, then calls `Error_Handler()` — halting the system instead of continuing in an unknown state. |

`main.c` wraps every startup-critical call (`Moteur_init`, `Robot_Init`,
`Robot_Start`, `Moustache_Init`, `ADXL343_Init`, `xTaskCreate`, `lidar_init`)
in `ROBOT_ASSERT`: a robot that can't confirm its motors and sensors are
correctly configured should never start moving.

Logging (`ROBOT_LOG_ERROR` / `ROBOT_LOG_INFO`, printf-based, retargeted to
UART4) can be stripped entirely from a production build by defining
`ROBOT_LOG_ENABLE=0` at the build-system level, without touching a single
call site.

## 7. Concurrency model

The robot's shared state (`h_Robot robot`, defined in `main.c`) is written
from several FreeRTOS tasks: the two whisker tasks (`Moustache.c`), the tap
handler and mode-change tasks, and the heading-control task (`main.c`).

- `h_Robot` owns a `SemaphoreHandle_t lock` mutex, created in `Robot_Init()`.
  `Robot_Start()`, `Robot_Stop()`, `Robot_Recule()` and `Robot_setAngle()`
  all acquire it (with a bounded `ROBOT_LOCK_TIMEOUT_MS` timeout) before
  touching direction/speed/motor state — so any task can call them safely.
- `robot.mode` is a single-byte flag, deliberately read/written **without**
  the mutex: aligned byte accesses are atomic on Cortex-M, and mode changes
  only need to be *eventually consistent*, not synchronized with a specific
  motor command. This trade-off is documented at the field's declaration in
  `MoteurPWM.h`.
- The lidar point cloud (`lidar_point[]`, `lidar_X2_driver.c`) has a single
  writer (`lidarTask` / `lidar_process()`) and is read by other tasks
  without additional locking; treat a read as "recent", not as an atomic
  snapshot of the whole array.
- `readTrame()` is only ever invoked from the UART3 RX-complete ISR — a
  single caller, so its internal state machine needs no locking.

## 8. Static analysis

The application layer compiles warning-free under:

```bash
arm-none-eabi-gcc -std=gnu11 -Wall -Wextra ...
```

For deeper static analysis, [cppcheck](https://cppcheck.sourceforge.io/) can
be run against the application sources only (vendor code excluded):

```bash
cppcheck --enable=warning,style,performance,portability \
  --suppress=missingIncludeSystem \
  -ICore/Inc \
  Core/Src/ADXL343.c Core/Src/MoteurPWM.c Core/Src/Moustache.c \
  Core/Src/lidar_X2_driver.c Core/Src/tab.c Core/Src/main.c
```

## 9. Versioning & changelog

The firmware follows [Semantic Versioning](https://semver.org/)
(`ROBOT_FW_VERSION_MAJOR.MINOR.PATCH`, defined in `robot_common.h`). See
[`CHANGELOG.md`](CHANGELOG.md) for the full history of notable changes.

## 10. Known limitations & roadmap

- `robotAngle` (in `main.c`) currently applies a fixed `ROBOT_ANGLE_STEP_DEG`
  (+90°) step per tick as a placeholder; lidar-driven heading selection is
  sketched out in a comment but not yet wired in.
- `tab.h` / `tab.c` hold a canned lidar byte stream, handy for bench-testing
  the UART reception/decoding path without a physical lidar attached — but
  nothing in `main.c` currently replays it (`sendTab`).
- There's no host-side unit test harness yet. The pure-computation functions
  (`lidar_calculatingDistance`, `lidar_calculatingAngle`, `lidar_checksum`,
  `lidar_extractDataFromTrame`) have zero HAL dependency and are great first
  candidates for a Ceedling/Unity or GoogleTest suite built and run on the
  host rather than the target.

## 11. License

Vendor code (`Drivers/`, `Middlewares/`, and the CubeMX-generated files
under `Core/`) is distributed under STMicroelectronics' / FreeRTOS'
respective licenses — see the header of each file and
`Middlewares/Third_Party/FreeRTOS/Source/LICENSE`. The application-level
code (accelerometer, motor, whisker and lidar drivers, `main.c`) is provided
as-is for educational purposes.

---

<p align="center">Made with 🔧 and a lot of ☕ — happy hacking!</p>
