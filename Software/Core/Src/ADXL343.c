/**
 ******************************************************************************
 * @file    ADXL343.c
 * @author  Aliou LY (aliou.ly@ensea.fr)
 * @brief   Driver for the Analog Devices ADXL343 3-axis accelerometer.
 * @version 1.0.0
 * @date    2024-11-21
 *
 * @copyright Copyright (c) 2024
 ******************************************************************************
 */
#include "ADXL343.h"

/** I2C timeout used for every transaction performed by this driver. */
#define ADXL343_I2C_TIMEOUT_MS (100U)

/**
 * @brief Read @p size bytes starting at register @p reg.
 * @param[in]  Instance Device instance (provides the I2C handle).
 * @param[in]  reg      First register address to read.
 * @param[out] buf      Destination buffer, at least @p size bytes.
 * @param[in]  size     Number of bytes to read.
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p Instance or @p buf is NULL, or @p size is 0.
 * @retval ROBOT_ERROR_BUS I2C transaction failed.
 */
static robot_status_t ADXL343_I2C_Read(ADXL343_InstanceDef_t *Instance, uint8_t reg, uint8_t *buf, uint16_t size)
{
    if ((Instance == NULL) || (buf == NULL) || (size == 0U))
    {
        return ROBOT_ERROR_NULL_PARAM;
    }
    if (HAL_I2C_Mem_Read(Instance->hi2c, ADXL343_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                          buf, size, ADXL343_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return ROBOT_ERROR_BUS;
    }
    return ROBOT_OK;
}

/**
 * @brief Write @p size bytes starting at register @p reg.
 * @param[in] Instance Device instance (provides the I2C handle).
 * @param[in] reg      First register address to write.
 * @param[in] buf      Source buffer, at least @p size bytes.
 * @param[in] size     Number of bytes to write.
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p Instance or @p buf is NULL, or @p size is 0.
 * @retval ROBOT_ERROR_BUS I2C transaction failed.
 */
static robot_status_t ADXL343_I2C_Write(ADXL343_InstanceDef_t *Instance, uint8_t reg, uint8_t *buf, uint16_t size)
{
    if ((Instance == NULL) || (buf == NULL) || (size == 0U))
    {
        return ROBOT_ERROR_NULL_PARAM;
    }
    if (HAL_I2C_Mem_Write(Instance->hi2c, ADXL343_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT,
                           buf, size, ADXL343_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return ROBOT_ERROR_BUS;
    }
    return ROBOT_OK;
}

robot_status_t ADXL343_Init(ADXL343_InstanceDef_t *Instance, I2C_HandleTypeDef *hi2c)
{
    if ((Instance == NULL) || (hi2c == NULL))
    {
        ROBOT_LOG_ERROR("ADXL343: init called with a NULL parameter");
        return ROBOT_ERROR_NULL_PARAM;
    }

    Instance->hi2c = hi2c;
    Instance->accX = 0.0f;
    Instance->accY = 0.0f;
    Instance->accZ = 0.0f;
    Instance->is_initialized = false;

    robot_status_t status;
    uint8_t configData;
    uint8_t deviceID = 0;

    /* 1) Identify the chip before touching anything else. */
    status = ADXL343_I2C_Read(Instance, ADXL343_REG_DEVID, &deviceID, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to read DEVID (%s)", robot_status_to_str(status));
        return status;
    }
    if (deviceID != ADXL343_DEVID)
    {
        ROBOT_LOG_ERROR("ADXL343: unexpected DEVID (expected 0x%02X, got 0x%02X)", ADXL343_DEVID, deviceID);
        return ROBOT_ERROR_DEVICE_ID;
    }
    Instance->devID = deviceID;

    /* 2) Wake the device up (Measure bit of POWER_CTL). */
    configData = 0x08;
    status = ADXL343_I2C_Write(Instance, ADXL343_REG_POWER_CTL, &configData, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to configure POWER_CTL (%s)", robot_status_to_str(status));
        return status;
    }

    /* 3) Full resolution, +/-16 g. */
    configData = 0x0B;
    status = ADXL343_I2C_Write(Instance, ADXL343_REG_DATA_FORMAT, &configData, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to configure DATA_FORMAT (%s)", robot_status_to_str(status));
        return status;
    }
    Instance->range = RANGE_16G;

    status = ADXL343_SetOffset(Instance, 0, 0, 0);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to clear offsets (%s)", robot_status_to_str(status));
        return status;
    }

    /* 4) Interrupts disabled while we finish configuring tap detection. */
    configData = 0x00;
    status = ADXL343_I2C_Write(Instance, ADXL343_REG_INT_ENABLE, &configData, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to disable interrupts (%s)", robot_status_to_str(status));
        return status;
    }

    status = ADXL343_SetTapThreshold(Instance, 70);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to configure THRESH_TAP (%s)", robot_status_to_str(status));
        return status;
    }

    status = ADXL343_SetTapDuration(Instance, 90);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to configure DUR (%s)", robot_status_to_str(status));
        return status;
    }

    /* Enable tap detection on X and Y axes. */
    configData = 0x06;
    status = ADXL343_I2C_Write(Instance, ADXL343_REG_TAP_AXES, &configData, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to configure TAP_AXES (%s)", robot_status_to_str(status));
        return status;
    }

    configData = (uint8_t)RATE_200_HZ;
    status = ADXL343_I2C_Write(Instance, ADXL343_REG_BW_RATE, &configData, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to configure BW_RATE (%s)", robot_status_to_str(status));
        return status;
    }
    Instance->rate = RATE_200_HZ;

    /* Route the single-tap interrupt to the INT2 pin. */
    configData = 0x40;
    status = ADXL343_I2C_Write(Instance, ADXL343_REG_INT_MAP, &configData, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to configure INT_MAP (%s)", robot_status_to_str(status));
        return status;
    }

    /* Finally enable the single-tap interrupt source. */
    configData = 0x40;
    status = ADXL343_I2C_Write(Instance, ADXL343_REG_INT_ENABLE, &configData, 1);
    if (status != ROBOT_OK)
    {
        ROBOT_LOG_ERROR("ADXL343: failed to enable interrupts (%s)", robot_status_to_str(status));
        return status;
    }

    Instance->is_initialized = true;
    ROBOT_LOG_INFO("ADXL343: initialization successful (DEVID=0x%02X)", deviceID);
    return ROBOT_OK;
}

robot_status_t ADXL343_SetOffset(ADXL343_InstanceDef_t *Instance, uint8_t ofsX, uint8_t ofsY, uint8_t ofsZ)
{
    uint8_t offsetData[3] = { ofsX, ofsY, ofsZ };
    return ADXL343_I2C_Write(Instance, ADXL343_REG_OFSX, offsetData, sizeof(offsetData));
}

robot_status_t ADXL343_GetOffset(ADXL343_InstanceDef_t *Instance, uint8_t *ofsX, uint8_t *ofsY, uint8_t *ofsZ)
{
    if ((ofsX == NULL) || (ofsY == NULL) || (ofsZ == NULL))
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    uint8_t offsetData[3];
    robot_status_t status = ADXL343_I2C_Read(Instance, ADXL343_REG_OFSX, offsetData, sizeof(offsetData));
    if (status != ROBOT_OK)
    {
        return status;
    }

    *ofsX = offsetData[0];
    *ofsY = offsetData[1];
    *ofsZ = offsetData[2];

    return ROBOT_OK;
}

robot_status_t ADXL343_ClearInterrupt(void)
{
    uint8_t interruptSource = 0;

    if (HAL_I2C_Mem_Read(&ADXL343I2C, ADXL343_ADDRESS, ADXL343_REG_INT_SOURCE,
                          I2C_MEMADD_SIZE_8BIT, &interruptSource, 1, ADXL343_I2C_TIMEOUT_MS) != HAL_OK)
    {
        return ROBOT_ERROR_BUS;
    }
    return ROBOT_OK;
}

robot_status_t ADXL343_ReadAcceleration(ADXL343_InstanceDef_t *Instance)
{
    if (Instance == NULL)
    {
        return ROBOT_ERROR_NULL_PARAM;
    }
    if (!Instance->is_initialized)
    {
        return ROBOT_ERROR_NOT_INIT;
    }

    uint8_t data[6];
    robot_status_t status = ADXL343_I2C_Read(Instance, ADXL343_REG_DATAX0, data, sizeof(data));
    if (status != ROBOT_OK)
    {
        return status;
    }

    int16_t rawX = (int16_t)((data[1] << 8) | data[0]);
    int16_t rawY = (int16_t)((data[3] << 8) | data[2]);
    int16_t rawZ = (int16_t)((data[5] << 8) | data[4]);

    /* 32 LSB/g at full resolution (datasheet, +/-16 g range, 13-bit mode). */
    Instance->accX = (float)rawX / 32.0f;
    Instance->accY = (float)rawY / 32.0f;
    Instance->accZ = (float)rawZ / 32.0f;

    return ROBOT_OK;
}

robot_status_t ADXL343_SetTapThreshold(ADXL343_InstanceDef_t *Instance, uint8_t threshold)
{
    return ADXL343_I2C_Write(Instance, ADXL343_REG_THRESH_TAP, &threshold, 1);
}

robot_status_t ADXL343_SetTapDuration(ADXL343_InstanceDef_t *Instance, uint8_t duration)
{
    return ADXL343_I2C_Write(Instance, ADXL343_REG_DUR, &duration, 1);
}
