/**
 ******************************************************************************
 * @file    ADXL343.h
 * @author  Aliou LY (aliou.ly@ensea.fr)
 * @brief   Driver for the Analog Devices ADXL343 3-axis accelerometer.
 *
 * @details This driver talks to the ADXL343 over I2C and exposes a small
 *          instance-based API used to:
 *            - probe the device (WHO_AM_I check),
 *            - configure the measurement range / output data rate,
 *            - configure single-tap detection (used on the robot as a
 *              "bump" / mode-switch sensor),
 *            - read acceleration samples on X/Y/Z.
 *
 * @note    Only single-tap detection is configured by ADXL343_Init(). The
 *          resulting interrupt is expected to be wired to an EXTI line and
 *          handled by the application (see main.c / HAL_GPIO_EXTI_Callback).
 *
 * @par Thread-safety
 * This driver is **not** reentrant: a given ::ADXL343_InstanceDef_t must not
 * be accessed concurrently from more than one task unless the caller
 * provides its own external serialization (e.g. because the underlying I2C
 * bus is otherwise shared, in which case that serialization must already
 * exist at the bus level).
 *
 * @version 1.0.0
 * @date    2024-11-21
 *
 * @copyright Copyright (c) 2024
 ******************************************************************************
 */
#ifndef ADXL343_H
#define ADXL343_H

#include <stdint.h>
#include "i2c.h"
#include "robot_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @defgroup ADXL343_Address 7-bit I2C address (already shifted for HAL) */
/** @{ */
#define ADXL343_ADDRESS (0x53U << 1) /**< I2C address with ALT ADDRESS pin low. */
#define ADXL343_DEVID   (0xE5U)      /**< Expected content of the DEVID register. */
/** @} */

/** @defgroup ADXL343_Registers Register map (partial) */
/** @{ */
#define ADXL343_REG_DEVID         (0x00U)
#define ADXL343_REG_THRESH_TAP    (0x1DU)
#define ADXL343_REG_OFSX          (0x1EU)
#define ADXL343_REG_OFSY          (0x1FU)
#define ADXL343_REG_OFSZ          (0x20U)
#define ADXL343_REG_DUR           (0x21U)
#define ADXL343_REG_ACT_INACT_CTL (0x27U)
#define ADXL343_REG_TAP_AXES      (0x2AU)
#define ADXL343_REG_BW_RATE       (0x2CU)
#define ADXL343_REG_POWER_CTL     (0x2DU)
#define ADXL343_REG_INT_ENABLE    (0x2EU)
#define ADXL343_REG_INT_MAP       (0x2FU)
#define ADXL343_REG_INT_SOURCE    (0x30U)
#define ADXL343_REG_DATA_FORMAT   (0x31U)
#define ADXL343_REG_DATAX0        (0x32U)
#define ADXL343_REG_DATAX1        (0x33U)
#define ADXL343_REG_DATAY0        (0x34U)
#define ADXL343_REG_DATAY1        (0x35U)
#define ADXL343_REG_DATAZ0        (0x36U)
#define ADXL343_REG_DATAZ1        (0x37U)
#define ADXL343_REG_FIFO_CTL      (0x38U)
/** @} */

/** Default I2C bus instance used by the standalone helpers (ADXL343_ClearInterrupt). */
#define ADXL343I2C hi2c1

/**
 * @brief Runtime instance of a single ADXL343 device.
 * @note  Zero-initialize (or pass through ADXL343_Init()) before use;
 *        ::is_initialized is used internally to reject calls on a
 *        not-yet-configured instance.
 */
typedef struct
{
    I2C_HandleTypeDef *hi2c; /**< HAL I2C bus the device is connected to. */
    uint8_t range;           /**< Currently configured full-scale range (::ADXL343_range_t). */
    uint8_t rate;            /**< Currently configured output data rate (::ADXL343_rate_t). */
    uint8_t devID;           /**< Device ID read back at init time. */
    float accX;              /**< Last acceleration measured on X, in g. */
    float accY;              /**< Last acceleration measured on Y, in g. */
    float accZ;              /**< Last acceleration measured on Z, in g. */
    bool is_initialized;     /**< Set to true once ADXL343_Init() succeeds. */
} ADXL343_InstanceDef_t;

/**
 * @brief Output data rate values for the BW_RATE register.
 */
typedef enum
{
    RATE_3200_HZ = 0x0F,
    RATE_1600_HZ = 0x0E,
    RATE_800_HZ  = 0x0D,
    RATE_400_HZ  = 0x0C,
    RATE_200_HZ  = 0x0B,
    RATE_100_HZ  = 0x0A,
    RATE_50_HZ   = 0x09,
    RATE_25_HZ   = 0x08,
    RATE_12_5_HZ = 0x07,
    RATE_6_25_HZ = 0x06,
    RATE_3_13_HZ = 0x05,
    RATE_1_56_HZ = 0x04,
    RATE_0_78_HZ = 0x03,
    RATE_0_39_HZ = 0x02,
    RATE_0_20_HZ = 0x01,
    RATE_0_10_HZ = 0x00
} ADXL343_rate_t;

/**
 * @brief Full-scale range values for the DATA_FORMAT register.
 */
typedef enum
{
    RANGE_2G  = 0x0,
    RANGE_4G  = 0x1,
    RANGE_8G  = 0x2,
    RANGE_16G = 0x3
} ADXL343_range_t;

/**
 * @brief Probe and configure the ADXL343 (measurement + single-tap detection).
 *
 * @param[in,out] Instance  Instance to initialize. Must not be NULL.
 * @param[in]     hi2c      HAL I2C handle used to reach the sensor. Must not be NULL.
 *
 * @retval ROBOT_OK                 Success.
 * @retval ROBOT_ERROR_NULL_PARAM   @p Instance or @p hi2c is NULL.
 * @retval ROBOT_ERROR_DEVICE_ID    DEVID readback did not match ::ADXL343_DEVID.
 * @retval ROBOT_ERROR_BUS          An I2C transaction failed.
 */
robot_status_t ADXL343_Init(ADXL343_InstanceDef_t *Instance, I2C_HandleTypeDef *hi2c);

/**
 * @brief Write the X/Y/Z offset compensation registers (OFSX/OFSY/OFSZ).
 *
 * @param[in] Instance Target device instance. Must be initialized.
 * @param[in] ofsX     Offset for the X axis (15.6 mg / LSB).
 * @param[in] ofsY     Offset for the Y axis (15.6 mg / LSB).
 * @param[in] ofsZ     Offset for the Z axis (15.6 mg / LSB).
 *
 * @retval ROBOT_OK               Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p Instance is NULL.
 * @retval ROBOT_ERROR_BUS        I2C write error.
 */
robot_status_t ADXL343_SetOffset(ADXL343_InstanceDef_t *Instance, uint8_t ofsX, uint8_t ofsY, uint8_t ofsZ);

/**
 * @brief Read back the X/Y/Z offset compensation registers.
 *
 * @param[in]  Instance Target device instance. Must be initialized.
 * @param[out] ofsX     Receives the X offset. Must not be NULL.
 * @param[out] ofsY     Receives the Y offset. Must not be NULL.
 * @param[out] ofsZ     Receives the Z offset. Must not be NULL.
 *
 * @retval ROBOT_OK               Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p Instance, @p ofsX, @p ofsY or @p ofsZ is NULL.
 * @retval ROBOT_ERROR_BUS        I2C read error.
 */
robot_status_t ADXL343_GetOffset(ADXL343_InstanceDef_t *Instance, uint8_t *ofsX, uint8_t *ofsY, uint8_t *ofsZ);

/**
 * @brief Read the latest acceleration sample and update @c Instance->accX/Y/Z.
 *
 * @param[in,out] Instance Target device instance. Must be initialized.
 *
 * @retval ROBOT_OK               Success; @c accX/accY/accZ updated, in g.
 * @retval ROBOT_ERROR_NULL_PARAM @p Instance is NULL.
 * @retval ROBOT_ERROR_NOT_INIT   @p Instance was never successfully initialized.
 * @retval ROBOT_ERROR_BUS        I2C read error.
 */
robot_status_t ADXL343_ReadAcceleration(ADXL343_InstanceDef_t *Instance);

/**
 * @brief Configure the single-tap detection threshold (THRESH_TAP).
 * @param[in] Instance  Target device instance. Must be initialized.
 * @param[in] threshold Threshold, 62.5 mg / LSB (0 is undesirable, see datasheet).
 * @retval ROBOT_OK Success. @retval ROBOT_ERROR_BUS I2C write error.
 */
robot_status_t ADXL343_SetTapThreshold(ADXL343_InstanceDef_t *Instance, uint8_t threshold);

/**
 * @brief Configure the single-tap detection duration (DUR).
 * @param[in] Instance Target device instance. Must be initialized.
 * @param[in] duration Maximum event duration, 625 us / LSB.
 * @retval ROBOT_OK Success. @retval ROBOT_ERROR_BUS I2C write error.
 */
robot_status_t ADXL343_SetTapDuration(ADXL343_InstanceDef_t *Instance, uint8_t duration);

/**
 * @brief Clear a pending tap interrupt by reading INT_SOURCE.
 *
 * @note Uses the default bus defined by ::ADXL343I2C, not an explicit instance.
 * @retval ROBOT_OK Success. @retval ROBOT_ERROR_BUS I2C read error.
 */
robot_status_t ADXL343_ClearInterrupt(void);

#ifdef __cplusplus
}
#endif

#endif /* ADXL343_H */
