/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main.c
 * @brief   Application entry point: peripheral init, FreeRTOS task creation
 *          and top-level interrupt callbacks for the "chat et souris" robot.
 *
 * @details High-level behaviour:
 *            - The robot drives forward by default (::Robot_Start).
 *            - Two whisker/bumper switches (Moustache.c) trigger a reverse or
 *              a resume of forward motion when the robot hits an obstacle.
 *            - A tap on the ADXL343 accelerometer (mounted as a shock sensor)
 *              stops the robot and toggles the behaviour mode (0: "chat",
 *              1: "souris").
 *            - A push-button (CHAT_SOURIS_Pin) also toggles the behaviour
 *              mode directly.
 *            - The X2 lidar streams range data over UART3; each frame is
 *              reassembled in the UART RX ISR and handed off to the lidar
 *              task for decoding.
 *            - TIM2 periodically wakes the ::robotAngle task, which is meant
 *              to steer the robot using the current lidar point cloud.
 *
 * @par Startup failure policy
 * Every peripheral driver used by this application (accelerometer, motors,
 * whiskers) reports a ::robot_status_t. A failure during startup is treated
 * as unrecoverable: it is logged and routed to Error_Handler() via
 * ::ROBOT_ASSERT rather than letting the robot run with a partially
 * initialized subsystem.
 *
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "robot_common.h"
#include "tab.h"
#include "lidar_X2_driver.h"
#include "MoteurPWM.h"
#include "Moustache.h"
#include "ADXL343.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/** Fixed heading step applied by ::robotAngle on every TIM2 tick (placeholder
 *  test pattern; see the README's "known limitations" section). */
#define ROBOT_ANGLE_STEP_DEG (90.0f)

/** FreeRTOS task stack sizes (in 32-bit words) and priorities. */
#define TASK_STACK_LIDAR_WORDS   (512U)
#define TASK_STACK_LED_WORDS     (256U)
#define TASK_STACK_MODE_WORDS    (128U)
#define TASK_STACK_TAP_WORDS     (128U)
#define TASK_STACK_INIT_WORDS    (256U)
#define TASK_STACK_ANGLE_WORDS   (256U)

#define TASK_PRIORITY_LIDAR (2U)
#define TASK_PRIORITY_LED   (2U)
#define TASK_PRIORITY_MODE  (5U)
#define TASK_PRIORITY_TAP   (5U)
#define TASK_PRIORITY_INIT  (7U)
#define TASK_PRIORITY_ANGLE (2U)

#define LED_BLINK_PERIOD_MS (500U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern uint8_t rxByte;                        /**< Defined in lidar_X2_driver.c: single-byte UART RX staging buffer. */
extern float lidar_point[LIDAR_SIZE_POINT];   /**< Defined in lidar_X2_driver.c: last known lidar point cloud. */

/* FreeRTOS task handles. */
static TaskHandle_t initTaskHandle = NULL;
static TaskHandle_t lidarTaskHandle = NULL;
static TaskHandle_t ledBlinkTaskHandle = NULL;
static TaskHandle_t modeTaskHandle = NULL;
static TaskHandle_t setangleTaskHandle = NULL;
static TaskHandle_t tapDetectedTaskHandle = NULL;

/* Robot and peripheral instances. */
static Moteur_HandleTypeDef moteur_droit;
static Moteur_HandleTypeDef moteur_gauche;
h_Robot robot; /**< Shared with MoteurPWM.c / Moustache.c via extern. */
static ADXL343_InstanceDef_t ADXL343;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
int __io_putchar(int chr);
static void initTask(void *pvParameters);
static void lidarTask(void *pvParameters);
static void robotAngle(void *param);
static void ledBlinkTask(void *pvParameters);
static void modeChange(void *param);
static void TapDetected(void *param);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_TIM16_Init();
    MX_UART4_Init();
    MX_USART3_UART_Init();
    MX_I2C1_Init();
    MX_TIM2_Init();
    /* USER CODE BEGIN 2 */

    /* Application/peripheral initialization. Any failure here is treated as
     * fatal: the robot must not start moving with a partially configured
     * subsystem (see ROBOT_ASSERT in robot_common.h). */
    ROBOT_ASSERT(Moteur_init(&moteur_droit, &htim1, TIM_CHANNEL_1) == ROBOT_OK);
    ROBOT_ASSERT(Moteur_init(&moteur_gauche, &htim1, TIM_CHANNEL_2) == ROBOT_OK);
    ROBOT_ASSERT(Robot_Init(&robot, &moteur_droit, &moteur_gauche) == ROBOT_OK);
    ROBOT_ASSERT(Robot_Start(&robot) == ROBOT_OK);
    ROBOT_ASSERT(Moustache_Init() == ROBOT_OK);
    ROBOT_ASSERT(ADXL343_Init(&ADXL343, &hi2c1) == ROBOT_OK);
    HAL_TIM_Base_Start_IT(&htim2);

    /* Create FreeRTOS tasks. */
    ROBOT_ASSERT(xTaskCreate(lidarTask, "LidarTask", TASK_STACK_LIDAR_WORDS, NULL,
                              TASK_PRIORITY_LIDAR, &lidarTaskHandle) == pdPASS);
    ROBOT_ASSERT(xTaskCreate(ledBlinkTask, "LedBlinkTask", TASK_STACK_LED_WORDS, NULL,
                              TASK_PRIORITY_LED, &ledBlinkTaskHandle) == pdPASS);
    ROBOT_ASSERT(xTaskCreate(modeChange, "ModeChangeTask", TASK_STACK_MODE_WORDS, NULL,
                              TASK_PRIORITY_MODE, &modeTaskHandle) == pdPASS);
    ROBOT_ASSERT(xTaskCreate(TapDetected, "TapDetectedTask", TASK_STACK_TAP_WORDS, NULL,
                              TASK_PRIORITY_TAP, &tapDetectedTaskHandle) == pdPASS);
    ROBOT_ASSERT(xTaskCreate(initTask, "InitTask", TASK_STACK_INIT_WORDS, NULL,
                              TASK_PRIORITY_INIT, &initTaskHandle) == pdPASS);
    ROBOT_ASSERT(xTaskCreate(robotAngle, "RobotAngleTask", TASK_STACK_ANGLE_WORDS, NULL,
                              TASK_PRIORITY_ANGLE, &setangleTaskHandle) == pdPASS);
    /* USER CODE END 2 */

    /* Call init function for freertos objects (in cmsis_os2.c) */
    MX_FREERTOS_Init();

    /* Start scheduler */
    osKernelStart();

    /* We should never get here as control is now taken by the scheduler */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* Heartbeat: this loop only runs if the scheduler failed to start. */
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
        HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
        HAL_Delay(LED_BLINK_PERIOD_MS);
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
    }
    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
    RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

    /** Configure the main internal regulator output voltage
     */
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
    RCC_OscInitStruct.PLL.PLLN = 85;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
            | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/**
 * @brief One-shot task that arms the lidar UART reception, then deletes itself.
 * @param[in] pvParameters Unused.
 */
static void initTask(void *pvParameters)
{
    (void)pvParameters;
    ROBOT_ASSERT(lidar_init() == ROBOT_OK);
    vTaskDelete(NULL);
}

/**
 * @brief Decodes lidar frames as they become available.
 * @param[in] pvParameters Unused.
 */
static void lidarTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != 0U)
        {
            lidar_process();
        }
    }
}

/**
 * @brief Periodic robot heading update, driven by TIM2 (see
 *        HAL_TIM_PeriodElapsedCallback below).
 *
 * @note The lidar-based heading selection is currently disabled (commented
 *       out below); the task instead applies a fixed ::ROBOT_ANGLE_STEP_DEG
 *       step each period as a placeholder / test pattern.
 *
 * @param[in] param Unused.
 */
static void robotAngle(void *param)
{
    (void)param;
    float angle = 0.0f;

    for (;;)
    {
        if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != 0U)
        {
            angle += ROBOT_ANGLE_STEP_DEG;

            /* Example of how the lidar point cloud could instead pick the
             * heading with the largest clear distance:
             *
             * float distance = lidar_point[0];
             * for (int i = 1; i < LIDAR_SIZE_POINT; i++) {
             *     if (lidar_point[i] > distance && lidar_point[i] != 0) {
             *         distance = lidar_point[i];
             *         angle = (float)i;
             *     }
             * }
             */

            ROBOT_LOG_INFO("Robot: new target heading = %.1f deg", (double)angle);
            (void)Robot_setAngle(&robot, angle);
        }
    }
}

/**
 * @brief Blinks a status LED whose color/pin depends on the current mode.
 * @param[in] pvParameters Unused.
 */
static void ledBlinkTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        if (robot.mode == 0U)
        {
            HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
        }
        else
        {
            HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
        }
        vTaskDelay(pdMS_TO_TICKS(LED_BLINK_PERIOD_MS));
    }
}

/**
 * @brief Toggles the robot behaviour mode (0: "chat", 1: "souris") on
 *        notification from the CHAT_SOURIS push-button.
 * @param[in] param Unused.
 */
static void modeChange(void *param)
{
    (void)param;

    for (;;)
    {
        if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != 0U)
        {
            robot.mode = (robot.mode == 0U) ? 1U : 0U;
        }
    }
}

/**
 * @brief Reacts to a tap detected by the ADXL343: stops the robot, clears
 *        the sensor interrupt and toggles the behaviour mode.
 * @param[in] param Unused.
 */
static void TapDetected(void *param)
{
    (void)param;

    for (;;)
    {
        if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != 0U)
        {
            (void)ADXL343_ClearInterrupt();
            (void)Robot_Stop(&robot);
            robot.mode = (robot.mode == 0U) ? 1U : 0U;
        }
    }
}

/* Interrupt callbacks -------------------------------------------------------*/

/**
 * @brief HAL EXTI callback, dispatched to the mode button, the ADXL343
 *        interrupt line and the whisker sensors.
 * @param[in] GPIO_Pin Pin that triggered the interrupt.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == CHAT_SOURIS_Pin)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(modeTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
    else if (GPIO_Pin == INT2_Pin)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(tapDetectedTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }

    Moustache_HandleInterrupt(GPIO_Pin);
}

/**
 * @brief HAL UART RX-complete callback: feeds the byte into the lidar frame
 *        reassembly state machine and re-arms reception for the next byte.
 * @param[in] huart UART instance that completed reception.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        if (readTrame(&rxByte))
        {
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            vTaskNotifyGiveFromISR(lidarTaskHandle, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
        HAL_UART_Receive_IT(&huart3, &rxByte, 1);
    }
}

/**
 * @brief Retargets printf()/puts() to UART4.
 * @param[in] chr Character to transmit.
 * @return The transmitted character.
 */
int __io_putchar(int chr)
{
    HAL_UART_Transmit(&huart4, (uint8_t *)&chr, 1, HAL_MAX_DELAY);
    return chr;
}
/* USER CODE END 4 */

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM6 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* USER CODE BEGIN Callback 0 */

    /* USER CODE END Callback 0 */
    if (htim->Instance == TIM6)
    {
        HAL_IncTick();
    }
    /* USER CODE BEGIN Callback 1 */
    if (htim->Instance == TIM2)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(setangleTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
    /* USER CODE END Callback 1 */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1)
    {
    }
    /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
