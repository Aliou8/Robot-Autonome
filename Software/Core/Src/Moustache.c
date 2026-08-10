/**
 ******************************************************************************
 * @file    Moustache.c
 * @brief   "Moustache" (whisker) bumper sensor handling.
 ******************************************************************************
 */
#include "Moustache.h"
#include "cmsis_os.h"
#include "MoteurPWM.h"

/** Robot instance shared with main.c / MoteurPWM.c. */
extern h_Robot robot;

/** Minimum time a whisker task waits after reacting, to debounce the switch. */
#define MOUSTACHE_DEBOUNCE_MS (500U)

/** Stack size (in 32-bit words) for each whisker task. */
#define MOUSTACHE_TASK_STACK_WORDS (128U)
#define MOUSTACHE_TASK_PRIORITY    (5U)

static TaskHandle_t cb_out1_task_handle = NULL;
static TaskHandle_t cb_out2_task_handle = NULL;

static void CB_OUT1_Task(void *pvParameters);
static void CB_OUT2_Task(void *pvParameters);

robot_status_t Moustache_Init(void)
{
    BaseType_t ok1 = xTaskCreate(CB_OUT1_Task, "CB_OUT1_Task", MOUSTACHE_TASK_STACK_WORDS,
                                  NULL, MOUSTACHE_TASK_PRIORITY, &cb_out1_task_handle);
    BaseType_t ok2 = xTaskCreate(CB_OUT2_Task, "CB_OUT2_Task", MOUSTACHE_TASK_STACK_WORDS,
                                  NULL, MOUSTACHE_TASK_PRIORITY, &cb_out2_task_handle);

    if ((ok1 != pdPASS) || (ok2 != pdPASS))
    {
        ROBOT_LOG_ERROR("Moustache: failed to create whisker task(s) (heap exhausted)");
        return ROBOT_ERROR;
    }

    return ROBOT_OK;
}

void Moustache_HandleInterrupt(uint16_t GPIO_Pin)
{
    BaseType_t higherPriorityTaskWoken = pdFALSE;

    if (GPIO_Pin == CB_OUT1_Pin)
    {
        vTaskNotifyGiveFromISR(cb_out1_task_handle, &higherPriorityTaskWoken);
    }
    else if (GPIO_Pin == CB_OUT2_Pin)
    {
        vTaskNotifyGiveFromISR(cb_out2_task_handle, &higherPriorityTaskWoken);
    }

    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

/**
 * @brief Task servicing the first whisker (CB_OUT1): resumes forward motion.
 * @param[in] pvParameters Unused (FreeRTOS task signature).
 */
static void CB_OUT1_Task(void *pvParameters)
{
    (void)pvParameters;

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        (void)Robot_Start(&robot);
        vTaskDelay(pdMS_TO_TICKS(MOUSTACHE_DEBOUNCE_MS));
    }
}

/**
 * @brief Task servicing the second whisker (CB_OUT2): reverses the robot.
 * @param[in] pvParameters Unused (FreeRTOS task signature).
 */
static void CB_OUT2_Task(void *pvParameters)
{
    (void)pvParameters;

    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        (void)Robot_Recule(&robot);
        vTaskDelay(pdMS_TO_TICKS(MOUSTACHE_DEBOUNCE_MS));
    }
}
