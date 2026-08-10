/**
 ******************************************************************************
 * @file    tab.h
 * @author  aliou
 * @date    2024-12-06
 * @brief   Canned lidar frame table used for offline / bench testing.
 *
 * @details ::sendTab contains a synthetic start-of-scan marker followed by a
 *          handful of pre-built X2 lidar frames (see lidar_X2_driver.h for
 *          the frame format). It lets the UART receive path
 *          (::readTrame / ::lidar_process) be exercised without a physical
 *          lidar connected, e.g. by looping it back over a UART or DMA.
 ******************************************************************************
 */
#ifndef INC_TAB_H_
#define INC_TAB_H_

#include <stdint.h>

#define TABLE_SIZE 457

/** Synthetic lidar byte stream: 1 start-of-scan frame + 5 data frames. */
extern uint8_t sendTab[TABLE_SIZE];

#endif /* INC_TAB_H_ */
