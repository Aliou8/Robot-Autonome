/**
 ******************************************************************************
 * @file    robot_common.h
 * @brief   Project-wide status codes, logging and assertion facilities.
 *
 * @details Every hand-written module in this project (as opposed to the
 *          STM32CubeMX-generated peripheral glue) reports errors through the
 *          shared ::robot_status_t enumeration instead of ad-hoc magic
 *          numbers, so that a caller can @c switch() on a single, documented
 *          set of outcomes regardless of which driver produced it.
 *
 *          Logging goes through ::ROBOT_LOG_ERROR / ::ROBOT_LOG_INFO so it
 *          can be redirected or fully compiled out (see ::ROBOT_LOG_ENABLE)
 *          for a production build without touching the call sites.
 *
 * @note    This header intentionally has no dependency on any peripheral
 *          header (i2c.h, usart.h, ...) so it can be included first by every
 *          module.
 ******************************************************************************
 */
#ifndef ROBOT_COMMON_H
#define ROBOT_COMMON_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @name Firmware version (semantic versioning: MAJOR.MINOR.PATCH) */
/** @{ */
#define ROBOT_FW_VERSION_MAJOR (1U)
#define ROBOT_FW_VERSION_MINOR (0U)
#define ROBOT_FW_VERSION_PATCH (0U)
/** @} */

/**
 * @brief Common status/error codes returned by the project's driver and
 *        application modules.
 *
 * @details ::ROBOT_OK is always @c 0 so that call sites can use the
 *          idiomatic `if (foo() != ROBOT_OK) { ... }` pattern. New codes
 *          must be appended at the end to keep binary compatibility with any
 *          external tooling (e.g. a host-side log decoder) that may rely on
 *          the numeric values.
 */
typedef enum
{
    ROBOT_OK = 0,             /**< Operation completed successfully. */
    ROBOT_ERROR,               /**< Unspecified failure. */
    ROBOT_ERROR_NULL_PARAM,    /**< A required pointer parameter was NULL. */
    ROBOT_ERROR_INVALID_PARAM, /**< A parameter was out of its valid range. */
    ROBOT_ERROR_BUS,           /**< Communication bus failure (I2C/UART/...). */
    ROBOT_ERROR_TIMEOUT,       /**< Operation did not complete in time (e.g. RTOS mutex/queue). */
    ROBOT_ERROR_NOT_INIT,      /**< Module or instance used before initialization. */
    ROBOT_ERROR_DEVICE_ID      /**< A device did not report the expected identifier. */
} robot_status_t;

/**
 * @brief Convert a ::robot_status_t to a short, human-readable string.
 * @param[in] status Status code to describe.
 * @return Constant string literal; never NULL, even for unknown codes.
 */
static inline const char *robot_status_to_str(robot_status_t status)
{
    switch (status)
    {
        case ROBOT_OK:                  return "OK";
        case ROBOT_ERROR:               return "ERROR";
        case ROBOT_ERROR_NULL_PARAM:    return "NULL_PARAM";
        case ROBOT_ERROR_INVALID_PARAM: return "INVALID_PARAM";
        case ROBOT_ERROR_BUS:           return "BUS_ERROR";
        case ROBOT_ERROR_TIMEOUT:       return "TIMEOUT";
        case ROBOT_ERROR_NOT_INIT:      return "NOT_INIT";
        case ROBOT_ERROR_DEVICE_ID:     return "DEVICE_ID";
        default:                        return "UNKNOWN";
    }
}

/** @name Logging
 *  Thin wrappers around printf() (retargeted to UART4, see main.c). Set
 *  ::ROBOT_LOG_ENABLE to 0 (e.g. from a build-system define) to strip all
 *  logging from a production build at compile time.
 */
/** @{ */
#ifndef ROBOT_LOG_ENABLE
#define ROBOT_LOG_ENABLE (1)
#endif

#if ROBOT_LOG_ENABLE
#include <stdio.h>
#define ROBOT_LOG_ERROR(fmt, ...) (void)printf("[ERR ] " fmt "\r\n", ##__VA_ARGS__)
#define ROBOT_LOG_INFO(fmt, ...)  (void)printf("[INFO] " fmt "\r\n", ##__VA_ARGS__)
#else
#define ROBOT_LOG_ERROR(fmt, ...) ((void)0)
#define ROBOT_LOG_INFO(fmt, ...)  ((void)0)
#endif
/** @} */

/**
 * @brief Lightweight runtime assertion for programmer errors (bad arguments,
 *        broken invariants) that must never happen in a correctly built
 *        image.
 *
 * @details Distinct from the ::robot_status_t error path, which is for
 *          conditions the caller is expected to handle (a sensor NAK-ing on
 *          the bus, a bad user input, ...). A failed ::ROBOT_ASSERT indicates
 *          a firmware bug: it logs the failing expression/location and halts
 *          via Error_Handler() (defined in main.c) rather than continuing in
 *          an unknown state.
 *
 * @param expr Boolean expression expected to be true.
 */
#define ROBOT_ASSERT(expr)                                                          \
    do {                                                                            \
        if (!(expr))                                                                \
        {                                                                           \
            ROBOT_LOG_ERROR("assert failed: %s (%s:%d)", #expr, __FILE__, __LINE__);\
            extern void Error_Handler(void);                                        \
            Error_Handler();                                                        \
        }                                                                           \
    } while (0)

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_COMMON_H */
