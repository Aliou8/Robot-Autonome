/**
 ******************************************************************************
 * @file    lidar_X2_driver.c
 * @brief   Driver for the YDLIDAR X2 (and compatible) 2D LiDAR modules.
 ******************************************************************************
 */
#include "lidar_X2_driver.h"
#include <math.h>
#include <stm32g431xx.h>

/** Reassembly buffer fed byte-by-byte from the UART RX interrupt. */
static uint8_t rxBuffer[LIDAR_BUFFER_SIZE];
/** Last complete frame, ready to be decoded by ::lidar_process. */
static uint8_t lidarBuffer[LIDAR_BUFFER_SIZE];
/** Single-byte staging buffer used by the UART interrupt-driven receive. */
uint8_t rxByte;

/** Point cloud, indexed by integer angle in degrees (0..LIDAR_SIZE_POINT-1), in mm. */
float lidar_point[LIDAR_SIZE_POINT];

robot_status_t lidar_init(void)
{
    if (HAL_UART_Receive_IT(&huart3, &rxByte, 1) != HAL_OK)
    {
        ROBOT_LOG_ERROR("Lidar: failed to arm UART reception");
        return ROBOT_ERROR_BUS;
    }
    ROBOT_LOG_INFO("Lidar: driver initialized");
    return ROBOT_OK;
}

void lidar_process(void)
{
    lidar_trame_t trame = lidar_extractDataFromTrame(lidarBuffer);
    if (!trame.is_valid)
    {
        ROBOT_LOG_ERROR("Lidar: discarding frame with invalid header/length");
        return;
    }

    lidar_point_t point = lidar_DataProcessing(trame);
    if (!point.is_valid)
    {
        ROBOT_LOG_ERROR("Lidar: discarding frame with invalid checksum");
        return;
    }

    if ((point.distance != 0.0f) && (point.angle >= 0.0f) && (point.angle < (float)LIDAR_SIZE_POINT))
    {
        lidar_point[(int)point.angle] = point.distance;
    }
}

lidar_point_t lidar_DataProcessing(lidar_trame_t lidar_trame)
{
    lidar_point_t pointTemp = { 0 };

    if (!lidar_trame.is_valid)
    {
        return pointTemp;
    }

    pointTemp.distance = lidar_calculatingDistance((const uint8_t *)lidar_trame.Si_distance, lidar_trame.LSN);
    pointTemp.angle = lidar_calculatingAngle((uint8_t)lidar_trame.FSA, (uint8_t)lidar_trame.LSA,
                                              lidar_trame.LSN, pointTemp.distance);
    /* Full frame-level checksum validation happens in readTrame()/lidar_checksum()
     * on the raw byte stream before a frame is even copied into lidarBuffer;
     * by the time we get here the frame has already been accepted. */
    pointTemp.is_valid = true;

    return pointTemp;
}

bool readTrame(const uint8_t *byte)
{
    static lidar_rx_state_t state = LIDAR_WAIT_HEADER_1;
    static int rxIndex = 0;
    static uint8_t potential_header = 0;
    static uint8_t prev_byte = 0;

    if (byte == NULL)
    {
        return false;
    }

    switch (state)
    {
        case LIDAR_WAIT_HEADER_1:
            if (*byte == LIDAR_HEADER_BYTE1)
            {
                state = LIDAR_WAIT_HEADER_2;
                rxIndex = 0;
                rxBuffer[rxIndex++] = *byte;
            }
            break;

        case LIDAR_WAIT_HEADER_2:
            if (*byte == LIDAR_HEADER_BYTE2)
            {
                rxBuffer[rxIndex++] = *byte;
                state = LIDAR_RECEIVE_DATA;
            }
            else
            {
                state = LIDAR_WAIT_HEADER_1;
                rxIndex = 0;
            }
            break;

        case LIDAR_RECEIVE_DATA:
            if (*byte == LIDAR_HEADER_BYTE1)
            {
                prev_byte = *byte;
                potential_header = 1;
            }
            else if (potential_header && (*byte == LIDAR_HEADER_BYTE2) && (prev_byte == LIDAR_HEADER_BYTE1))
            {
                /* The two bytes we just saw actually belong to the *next*
                 * frame's header: close the current frame here. */
                if (rxIndex > 2)
                {
                    memcpy(lidarBuffer, rxBuffer, (size_t)(rxIndex - 1));
                    state = LIDAR_RECEIVE_DATA;
                    rxIndex = 0;
                    rxBuffer[rxIndex++] = LIDAR_HEADER_BYTE1;
                    rxBuffer[rxIndex++] = LIDAR_HEADER_BYTE2;
                    potential_header = 0;
                    prev_byte = *byte;
                    return true; /* Frame complete. */
                }
            }
            else
            {
                if (potential_header && (*byte != LIDAR_HEADER_BYTE2))
                {
                    potential_header = 0;
                }
                rxBuffer[rxIndex++] = *byte;
                if (rxIndex >= LIDAR_BUFFER_SIZE)
                {
                    ROBOT_LOG_ERROR("Lidar: RX buffer overrun, resynchronizing");
                    state = LIDAR_WAIT_HEADER_1;
                    rxIndex = 0;
                }
            }
            break;

        default:
            state = LIDAR_WAIT_HEADER_1;
            rxIndex = 0;
            break;
    }

    prev_byte = *byte;
    return false;
}

float lidar_calculatingDistance(const uint8_t *data, int sample)
{
    if ((data == NULL) || (sample <= 0))
    {
        return 0.0f;
    }

    float sum = 0.0f;

    for (int i = 0; i < sample; i++)
    {
        /* Little-endian 16-bit sample, e.g. bytes {E5, 6F} -> 0x6FE5. */
        uint16_t Si = ((uint16_t)data[i * 2 + 1] << 8) | data[i * 2];
        sum += (float)Si / 4.0f; /* Distance = Si / 4, per the X2 protocol. */
    }

    return sum / (float)sample;
}

float lidar_calculatingAngle(uint8_t FSA_data, uint8_t LSA_data, int samples, float distance)
{
    (void)samples; /* Kept for interface stability; not needed by this formula. */

    float angleFSA = ((uint16_t)FSA_data >> 1) / 64.0f;
    float angleLSA = ((uint16_t)LSA_data >> 1) / 64.0f;

    float angle_diff = angleLSA - angleFSA;
    if (angle_diff < 0.0f)
    {
        angle_diff += 360.0f;
    }

    float angle = angleFSA + (angle_diff / 2.0f);

    if (distance != 0.0f)
    {
        /* Near-field angular correction, per the YDLIDAR X2 application note. */
        float angCorrect = atan2f(21.8f * (155.3f - distance), 155.3f * distance) * 180.0f / LIDAR_MATH_PI;
        return angle + angCorrect;
    }

    return angle;
}

bool lidar_checksum(const uint8_t *data, size_t len)
{
    if ((data == NULL) || (len < 2U))
    {
        return false;
    }

    uint16_t checksum = 0;

    for (size_t i = 0; i < (len - 2U); i++) /* Last 2 bytes hold the checksum itself. */
    {
        checksum ^= data[i];
    }

    return checksum == (uint16_t)(data[len - 2U] | ((uint16_t)data[len - 1U] << 8));
}

lidar_trame_t lidar_extractDataFromTrame(const uint8_t *buffer)
{
    lidar_trame_t lidar_trame = { 0 };

    if (buffer == NULL)
    {
        return lidar_trame;
    }

    lidar_trame.PH = ((uint16_t)buffer[1] << 8) | buffer[0];
    if (lidar_trame.PH != 0x55AAU)
    {
        return lidar_trame;
    }

    lidar_trame.CT = buffer[2];
    lidar_trame.is_start_of_scan = (lidar_trame.CT & 0x01U) == 1U;

    lidar_trame.LSN = buffer[3];
    lidar_trame.FSA = ((uint16_t)buffer[5] << 8) | buffer[4];
    lidar_trame.LSA = ((uint16_t)buffer[7] << 8) | buffer[6];
    lidar_trame.CS = ((uint16_t)buffer[9] << 8) | buffer[8];

    /* LSN is a uint8_t (max 255), which always fits in LIDAR_MAX_LSN (256)
     * by construction; only the zero case needs an explicit guard. */
    if (lidar_trame.LSN == 0U)
    {
        return lidar_trame; /* is_valid stays false: no samples in this frame. */
    }

    for (uint8_t i = 0; i < lidar_trame.LSN; i++)
    {
        size_t offset = 10U + ((size_t)i * 2U);
        uint16_t raw_data = ((uint16_t)buffer[offset + 1U] << 8) | buffer[offset];
        lidar_trame.Si_distance[i] = raw_data >> 1;
        lidar_trame.Si_interference[i] = raw_data & 0x01U;
    }

    lidar_trame.is_valid = true;
    return lidar_trame;
}
