/**
 ******************************************************************************
 * @file    lidar_X2_driver.h
 * @brief   Driver for the YDLIDAR X2 (and compatible) 2D LiDAR modules.
 *
 * @details The lidar streams binary "trames" (frames) over UART. Each frame
 *          starts with the header bytes ::LIDAR_HEADER_BYTE1 / ::LIDAR_HEADER_BYTE2,
 *          followed by a scan-flag byte, a sample count (LSN), the start/end
 *          angle codes (FSA/LSA), a checksum, then LSN 16-bit distance
 *          samples. This driver:
 *            - reassembles frames byte-by-byte from the UART RX interrupt
 *              (::readTrame),
 *            - validates a frame's checksum (::lidar_checksum),
 *            - decodes a raw frame into distance/interference samples
 *              (::lidar_extractDataFromTrame),
 *            - converts a decoded frame into a single averaged
 *              (angle, distance) point (::lidar_DataProcessing).
 *
 * @par Thread-safety
 * ::readTrame is a byte-level state machine meant to be called only from the
 * UART RX-complete interrupt (single caller, no locking needed). The global
 * point cloud buffer (::lidar_point) is written exclusively by
 * ::lidar_process (a single consumer task) and is expected to be read by
 * other tasks without additional synchronization; treat individual reads as
 * "recent, not necessarily atomic across the whole array" and design
 * consumers accordingly.
 *
 * @note The motor speed constants (::LIDAR_MOTOR_STOP / ::LIDAR_MOTOR_NORMAL_SPEED)
 *       and ::LIDAR_MOTOR_TIM_RELOAD are PWM duty-cycle / timer-reload values
 *       for the lidar's own spin motor, driven from TIM16 elsewhere in the project.
 ******************************************************************************
 */
#ifndef LIDAR_X2_DRIVER_H
#define LIDAR_X2_DRIVER_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

#include "usart.h"
#include "tim.h"
#include "robot_common.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LIDAR_MATH_PI (3.141592f)

#define LIDAR_RX_HEADER_SIZE   (7)
#define LIDAR_INFO_BUFFER_SIZE (20)

#define LIDAR_START_FLAG1    (0xA5)
#define LIDAR_START_FLAG2    (0x5A)
#define LIDAR_POINT_PER_PACK (40)
#define LIDAR_MAX_LSN         (256) /**< Maximum number of samples in a single frame. */
#define LIDAR_SIZE_POINT      (360) /**< Number of angular buckets kept by the application (1 deg resolution). */

#define LIDAR_HEADER_BYTE1 (0xAA) /**< First byte of a lidar frame header. */
#define LIDAR_HEADER_BYTE2 (0x55) /**< Second byte of a lidar frame header. */

/** Raw UART receive/reassembly buffer size: header + payload (2 bytes/sample). */
#define LIDAR_BUFFER_SIZE (12 + LIDAR_MAX_LSN * 2)

#define LIDAR_MOTOR_TIM_RELOAD (4250U - 1U) /**< TIM16 auto-reload value for the lidar spin motor PWM. */

/** @name Lidar spin-motor PWM duty cycle (TIM16 channel 1) */
/** @{ */
#define LIDAR_MOTOR_STOP          (50U)
#define LIDAR_MOTOR_NORMAL_SPEED  (35U)
/** @} */

/**
 * @brief Frame reassembly state machine states used by ::readTrame.
 */
typedef enum
{
    LIDAR_WAIT_HEADER_1, /**< Waiting for ::LIDAR_HEADER_BYTE1. */
    LIDAR_WAIT_HEADER_2, /**< Waiting for ::LIDAR_HEADER_BYTE2 right after HEADER_BYTE1. */
    LIDAR_RECEIVE_DATA   /**< Header found, accumulating payload bytes. */
} lidar_rx_state_t;

/**
 * @brief A single decoded (angle, distance) measurement.
 */
typedef struct
{
    float angle;      /**< Measurement angle, in degrees. */
    float distance;   /**< Measured distance, in millimeters. */
    bool is_valid;     /**< true if the frame checksum/decoding was accepted. */
} lidar_point_t;

/**
 * @brief One decoded raw lidar frame ("trame").
 */
typedef struct
{
    uint16_t PH;                                /**< Packet header, must equal 0x55AA. */
    uint8_t CT;                                 /**< Packet type / scan-start flag byte. */
    uint8_t LSN;                                 /**< Number of samples in this frame. */
    uint16_t FSA;                               /**< First sample angle code. */
    uint16_t LSA;                               /**< Last sample angle code. */
    uint16_t CS;                                 /**< Checksum. */
    uint16_t Si_distance[LIDAR_MAX_LSN];         /**< Raw distance code for each sample. */
    uint8_t Si_interference[LIDAR_MAX_LSN];      /**< Interference/low-confidence flag for each sample. */
    bool is_start_of_scan;                       /**< true if this frame starts a new 360 deg scan. */
    bool is_valid;                                /**< true if the header/length checks passed. */
} lidar_trame_t;

/**
 * @brief Start listening for lidar frames (arms the UART RX interrupt).
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_BUS Failed to arm UART reception.
 */
robot_status_t lidar_init(void);

/**
 * @brief Feed one received byte into the frame reassembly state machine.
 *
 * @details Call this from the UART RX-complete interrupt handler for every
 *          byte received on the lidar UART. Once a complete frame has been
 *          reassembled it is copied into the internal lidar frame buffer.
 *
 * @param[in] byte Pointer to the last byte received. Must not be NULL.
 * @retval true  A complete frame is available and ready for ::lidar_process.
 * @retval false Frame still in progress, or @p byte was NULL.
 */
bool readTrame(const uint8_t *byte);

/**
 * @brief Decode the last reassembled frame and update the point cloud buffer.
 *
 * @details Meant to be called from a task woken up (via task notification)
 *          each time ::readTrame reports a complete frame. Frames that fail
 *          the checksum are logged and discarded.
 */
void lidar_process(void);

/**
 * @brief Verify a frame's checksum.
 * @param[in] data Frame buffer. Must not be NULL.
 * @param[in] len  Frame length in bytes (checksum is the last 2 bytes). Must be >= 2.
 * @retval true  Checksum valid.
 * @retval false Checksum mismatch, or invalid arguments.
 */
bool lidar_checksum(const uint8_t *data, size_t len);

/**
 * @brief Reduce a decoded frame to a single averaged (angle, distance) point.
 * @param[in] lidar_trame Decoded frame.
 * @return The corresponding lidar_point_t. @c is_valid is false if
 *         @p lidar_trame itself was not valid.
 */
lidar_point_t lidar_DataProcessing(lidar_trame_t lidar_trame);

/**
 * @brief Average the distance samples of a frame.
 * @param[in] data   Pointer to the frame's Si_distance codes, read as raw bytes.
 * @param[in] sample Number of samples to average.
 * @return Average distance, in millimeters; 0 if @p sample is 0.
 */
float lidar_calculatingDistance(const uint8_t *data, int sample);

/**
 * @brief Compute the mean angle of a frame, with the near-field correction
 *        from the YDLIDAR application note.
 * @param[in] FSA_data Raw first-sample-angle byte.
 * @param[in] LSA_data Raw last-sample-angle byte.
 * @param[in] samples  Number of samples in the frame (unused by the current
 *                      implementation, kept for interface stability).
 * @param[in] distance Average distance for this frame, in millimeters.
 * @return Corrected mean angle, in degrees.
 */
float lidar_calculatingAngle(uint8_t FSA_data, uint8_t LSA_data, int samples, float distance);

/**
 * @brief Parse a raw frame buffer into a ::lidar_trame_t structure.
 * @param[in] buffer Raw frame bytes (as reassembled by ::readTrame). May be NULL.
 * @return Decoded frame, with @c is_valid set to false if @p buffer is NULL,
 *         the header does not match, or LSN is out of range.
 */
lidar_trame_t lidar_extractDataFromTrame(const uint8_t *buffer);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_X2_DRIVER_H */
