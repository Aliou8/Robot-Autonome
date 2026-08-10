/**
 ******************************************************************************
 * @file    MoteurPWM.c
 * @brief   PWM-based DC motor driver and differential-drive robot control.
 ******************************************************************************
 */
#include "MoteurPWM.h"
#include <stdlib.h>

/** Duty-cycle scaling factor: converts a "speed" unit into a timer compare value. */
#define MOTEUR_SPEED_TO_CCR_NUM (8500)
#define MOTEUR_SPEED_TO_CCR_DEN (500)

/** Default cruise speed applied to the right/left motor when driving straight. */
#define ROBOT_CRUISE_SPEED_DROITE (140)
#define ROBOT_CRUISE_SPEED_GAUCHE (180)

/** Motor speed saturation applied while turning. */
#define ROBOT_MAX_TURN_SPEED (290.0f)

/**
 * @brief Acquire @p robot 's mutex.
 * @return ROBOT_OK on success, ROBOT_ERROR_TIMEOUT if it could not be
 *         acquired within ::ROBOT_LOCK_TIMEOUT_MS.
 */
static robot_status_t Robot_Lock(h_Robot *robot)
{
    if (xSemaphoreTake(robot->lock, pdMS_TO_TICKS(ROBOT_LOCK_TIMEOUT_MS)) != pdTRUE)
    {
        ROBOT_LOG_ERROR("Robot: timed out acquiring the robot lock");
        return ROBOT_ERROR_TIMEOUT;
    }
    return ROBOT_OK;
}

/** @brief Release @p robot 's mutex (previously acquired by ::Robot_Lock). */
static void Robot_Unlock(h_Robot *robot)
{
    (void)xSemaphoreGive(robot->lock);
}

robot_status_t Moteur_init(Moteur_HandleTypeDef *moteur, TIM_HandleTypeDef *timer, uint32_t channel)
{
    if ((moteur == NULL) || (timer == NULL))
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    moteur->pwm_timer = timer;
    moteur->channel = channel;
    moteur->direction = MOTEUR_STOP;
    moteur->vitesse = 0;

    return ROBOT_OK;
}

robot_status_t Moteur_setDirection(Moteur_HandleTypeDef *moteur, char direction)
{
    if (moteur == NULL)
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    moteur->direction = direction;

    switch (direction)
    {
        case MOTEUR_AVANCER:
            HAL_TIM_PWM_Start(moteur->pwm_timer, moteur->channel);
            HAL_TIMEx_PWMN_Stop(moteur->pwm_timer, moteur->channel);
            break;

        case MOTEUR_RECULER:
            HAL_TIMEx_PWMN_Start(moteur->pwm_timer, moteur->channel);
            HAL_TIM_PWM_Stop(moteur->pwm_timer, moteur->channel);
            break;

        case MOTEUR_STOP:
        default:
            HAL_TIM_PWM_Stop(moteur->pwm_timer, moteur->channel);
            HAL_TIMEx_PWMN_Stop(moteur->pwm_timer, moteur->channel);
            break;
    }

    return ROBOT_OK;
}

robot_status_t Moteur_setSpeed(Moteur_HandleTypeDef *moteur, int speed)
{
    if (moteur == NULL)
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    int compareValue = (int)(speed * MOTEUR_SPEED_TO_CCR_NUM / MOTEUR_SPEED_TO_CCR_DEN);
    moteur->vitesse = speed;

    if (speed >= 0)
    {
        Moteur_setDirection(moteur, MOTEUR_AVANCER);
        __HAL_TIM_SET_COMPARE(moteur->pwm_timer, moteur->channel, compareValue);
    }
    else
    {
        Moteur_setDirection(moteur, MOTEUR_RECULER);
        __HAL_TIM_SET_COMPARE(moteur->pwm_timer, moteur->channel, abs(compareValue));
    }

    return ROBOT_OK;
}

robot_status_t Moteur_start(Moteur_HandleTypeDef *moteur)
{
    return Moteur_setDirection(moteur, MOTEUR_AVANCER);
}

robot_status_t Moteur_stop(Moteur_HandleTypeDef *moteur)
{
    return Moteur_setDirection(moteur, MOTEUR_STOP);
}

robot_status_t Moteur_recule(Moteur_HandleTypeDef *moteur)
{
    return Moteur_setDirection(moteur, MOTEUR_RECULER);
}

robot_status_t Robot_Init(h_Robot *robot, Moteur_HandleTypeDef *moteurD, Moteur_HandleTypeDef *moteurG)
{
    if ((robot == NULL) || (moteurD == NULL) || (moteurG == NULL))
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    robot->lock = xSemaphoreCreateMutex();
    if (robot->lock == NULL)
    {
        ROBOT_LOG_ERROR("Robot: failed to create the robot mutex (heap exhausted)");
        return ROBOT_ERROR;
    }

    robot->moteur_droite = moteurD;
    robot->moteur_gauche = moteurG;
    robot->omega = 0;
    robot->theta = 0;
    robot->vitesse = 0;
    robot->mode = 0; /* 0: mode "chat", 1: mode "souris" */
    robot->direction = MOTEUR_STOP;

    return ROBOT_OK;
}

robot_status_t Robot_Start(h_Robot *robot)
{
    if (robot == NULL)
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    robot_status_t status = Robot_Lock(robot);
    if (status != ROBOT_OK)
    {
        return status;
    }

    Moteur_setSpeed(robot->moteur_droite, ROBOT_CRUISE_SPEED_DROITE);
    Moteur_setSpeed(robot->moteur_gauche, ROBOT_CRUISE_SPEED_GAUCHE);
    robot->direction = MOTEUR_AVANCER;

    Robot_Unlock(robot);
    return ROBOT_OK;
}

robot_status_t Robot_Stop(h_Robot *robot)
{
    if (robot == NULL)
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    robot_status_t status = Robot_Lock(robot);
    if (status != ROBOT_OK)
    {
        return status;
    }

    Moteur_stop(robot->moteur_droite);
    Moteur_stop(robot->moteur_gauche);
    robot->direction = MOTEUR_STOP;

    Robot_Unlock(robot);
    return ROBOT_OK;
}

robot_status_t Robot_Recule(h_Robot *robot)
{
    if (robot == NULL)
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    robot_status_t status = Robot_Lock(robot);
    if (status != ROBOT_OK)
    {
        return status;
    }

    Moteur_setSpeed(robot->moteur_droite, -ROBOT_CRUISE_SPEED_DROITE);
    Moteur_setSpeed(robot->moteur_gauche, -ROBOT_CRUISE_SPEED_GAUCHE);
    robot->direction = MOTEUR_RECULER;

    Robot_Unlock(robot);
    return ROBOT_OK;
}

robot_status_t Robot_setAngle(h_Robot *robot, float angle)
{
    if (robot == NULL)
    {
        return ROBOT_ERROR_NULL_PARAM;
    }

    robot_status_t status = Robot_Lock(robot);
    if (status != ROBOT_OK)
    {
        return status;
    }

    /* Simple proportional turn: compute the angular speed needed to close
     * the heading error in one sampling period Ts, apply it differentially
     * to both wheels, let the robot settle, then resume straight cruise. */
    robot->omega = (2.0f / ROBOT_CONTROL_PERIOD_S) * (angle - robot->theta) + robot->omega;
    robot->moteur_droite->vitesse = robot->vitesse + robot->omega * ROBOT_WHEELBASE_M / 2.0f;
    robot->moteur_gauche->vitesse = robot->vitesse - robot->omega * ROBOT_WHEELBASE_M / 2.0f;

    if (robot->moteur_droite->vitesse > ROBOT_MAX_TURN_SPEED)  robot->moteur_droite->vitesse = ROBOT_MAX_TURN_SPEED;
    if (robot->moteur_droite->vitesse < -ROBOT_MAX_TURN_SPEED) robot->moteur_droite->vitesse = -ROBOT_MAX_TURN_SPEED;
    if (robot->moteur_gauche->vitesse > ROBOT_MAX_TURN_SPEED)  robot->moteur_gauche->vitesse = ROBOT_MAX_TURN_SPEED;
    if (robot->moteur_gauche->vitesse < -ROBOT_MAX_TURN_SPEED) robot->moteur_gauche->vitesse = -ROBOT_MAX_TURN_SPEED;

    Moteur_setSpeed(robot->moteur_droite, (int)robot->moteur_droite->vitesse);
    Moteur_setSpeed(robot->moteur_gauche, (int)robot->moteur_gauche->vitesse);

    HAL_Delay(200); /* Let the turn settle before resuming straight motion. */

    robot->theta = angle;

    /* Resume straight-line cruise. */
    Moteur_setSpeed(robot->moteur_droite, ROBOT_CRUISE_SPEED_DROITE);
    Moteur_setSpeed(robot->moteur_gauche, ROBOT_CRUISE_SPEED_GAUCHE);
    robot->omega = 0;
    robot->vitesse = (robot->moteur_gauche->vitesse + robot->moteur_droite->vitesse) * 0.5f;

    Robot_Unlock(robot);
    return ROBOT_OK;
}
