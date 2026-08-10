/**
 ******************************************************************************
 * @file    Moustache.h
 * @brief   "Moustache" (whisker) bumper sensor handling.
 *
 * @details The robot has two mechanical whisker/bumper switches wired to
 *          GPIO EXTI lines (CB_OUT1_Pin, CB_OUT2_Pin, see gpio.h). Each
 *          switch is serviced by its own FreeRTOS task so that a bump on one
 *          side reacts (reverse/resume) without blocking the other.
 *          Mutual exclusion between the two reactions is provided by the
 *          robot's own mutex (see MoteurPWM.h): Robot_Start()/Robot_Recule()
 *          are already thread-safe, so no extra locking is needed here.
 ******************************************************************************
 */
#ifndef MOUSTACHE_H
#define MOUSTACHE_H

#include <stdint.h>
#include "gpio.h"
#include "robot_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Create the whisker-handling FreeRTOS tasks.
 * @note Must be called once, after the RTOS objects it depends on exist and
 *       before the scheduler starts reacting to whisker interrupts.
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR Task creation failed (heap exhausted).
 */
robot_status_t Moustache_Init(void);

/**
 * @brief EXTI callback to invoke for every GPIO interrupt.
 *
 * @details Filters on CB_OUT1_Pin / CB_OUT2_Pin and notifies the matching
 *          whisker task from ISR context. Safe to call from
 *          HAL_GPIO_EXTI_Callback() for any pin; other pins are ignored.
 *
 * @param[in] GPIO_Pin Pin that triggered the EXTI interrupt.
 */
void Moustache_HandleInterrupt(uint16_t GPIO_Pin);

#ifdef __cplusplus
}
#endif

#endif /* MOUSTACHE_H */
