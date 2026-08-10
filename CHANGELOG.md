# Changelog

All notable changes to this project are documented in this file.
The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and versioning follows [Semantic Versioning](https://semver.org/).

## [1.0.0] — Industrial-grade rewrite

### Added
- `robot_common.h`: project-wide `robot_status_t` status codes, printf-based
  logging (`ROBOT_LOG_ERROR` / `ROBOT_LOG_INFO`, compile-time disable via
  `ROBOT_LOG_ENABLE`), and `ROBOT_ASSERT` for unrecoverable startup failures.
- `h_Robot` now owns an internal FreeRTOS mutex (`lock`); `Robot_Start()`,
  `Robot_Stop()`, `Robot_Recule()` and `Robot_setAngle()` are thread-safe.
- Full Doxygen documentation (`@brief`, `@param`, `@retval`, `@details`,
  thread-safety notes) on every application-layer header and source file.
- `Doxyfile` scoped to the application layer, generating HTML docs to
  `docs/html/`.
- Checksum validation (`lidar_checksum`) is now actually applied before a
  decoded lidar frame is accepted in `lidar_process()`; previously computed
  but unused.
- NULL-parameter and not-initialized checks on every public driver function.

### Changed
- All driver functions (`ADXL343_*`, `Moteur_*`, `Robot_*`, lidar frame
  decoding helpers) now return `robot_status_t` instead of ad-hoc
  `uint8_t`/`int` codes with inconsistent meanings across modules.
- Boolean-shaped return values (`readTrame`, `lidar_checksum`,
  `lidar_point_t.is_valid`, `lidar_trame_t.is_start_of_scan`/`is_valid`) now
  use `<stdbool.h>`'s `bool` instead of a bare `int`/`uint8_t`.
- `tab.h` / `tab.c`: the canned lidar test data array was moved from the
  header (risking multiple-definition issues if ever included from more
  than one translation unit) into `tab.c`, with `tab.h` only declaring it
  `extern`.
- Renamed several lidar macros to a consistent `LIDAR_` prefix
  (`SIZE_POINT` → `LIDAR_SIZE_POINT`, `MAX_LSN` → `LIDAR_MAX_LSN`,
  `HEADER_BYTE1/2` → `LIDAR_HEADER_BYTE1/2`, `TIMER_TIM_BASE` →
  `LIDAR_MOTOR_TIM_RELOAD`) to avoid collisions with unrelated identifiers.
- Motor/robot control constants (cruise speed, wheelbase, control period,
  turn-speed saturation, mutex timeout) extracted into named `#define`s.
- FreeRTOS task stack sizes/priorities in `main.c` extracted into named
  `#define`s instead of inline numeric literals.

### Fixed
- `ADXL343_SetOffset()`: the Z-axis offset (`ofsZ`) parameter is correctly
  written to the OFSZ register (previously silently dropped, sending an
  uninitialized third byte).
- Removed dead/unused globals and an unused `extern uint8_t flagDMA;`
  declaration with no matching definition anywhere in the project.
- Binary literals (`0b00`, ...) replaced with hex constants for strict
  C11 portability (binary literals are a GCC/C2x extension).

### Notes
- No behavioral change to vendor code: `Drivers/`, `Middlewares/`, and all
  STM32CubeMX-generated files in `Core/` are untouched.
