/**
 ******************************************************************************
 * @file    MoteurPWM.h
 * @brief   PWM-based DC motor driver and differential-drive robot control.
 *
 * @details Each wheel is driven by one timer channel configured in
 *          complementary PWM mode: the "positive" output drives the motor
 *          forward, the "negative" (N) output drives it backward, and both
 *          outputs are stopped to brake. ::h_Robot combines the left and
 *          right motor into a simple differential-drive robot with basic
 *          forward / backward / point-turn helpers.
 *
 * @par Thread-safety
 * ::h_Robot is shared between several FreeRTOS tasks (whisker bumpers, tap
 * detection, heading control, ...). Every ::h_Robot-level function
 * (Robot_Start, Robot_Stop, Robot_Recule, Robot_setAngle) takes the
 * instance's internal mutex before touching motor state, so calling them
 * concurrently from different tasks is safe. The lower-level Moteur_*()
 * functions operate on a single ::Moteur_HandleTypeDef and are **not**
 * internally synchronized; callers driving individual motors directly are
 * responsible for their own serialization.
 ******************************************************************************
 */
#ifndef MOTEUR_H
#define MOTEUR_H

#include <stdint.h>
#include "tim.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "robot_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @name Motor direction codes */
/** @{ */
#define MOTEUR_AVANCER 'A' /**< Drive forward. */
#define MOTEUR_RECULER 'R' /**< Drive backward. */
#define MOTEUR_STOP    'S' /**< Brake / stop. */
/** @} */

#define ROBOT_CONTROL_PERIOD_S (0.01f)  /**< Control loop sampling period Ts, in seconds. */
#define ROBOT_WHEELBASE_M      (0.158f) /**< Distance between the two wheels L, in meters. */

/** Timeout used when acquiring a robot's internal mutex from an API call. */
#define ROBOT_LOCK_TIMEOUT_MS (50U)

/**
 * @brief One PWM-driven DC motor.
 */
typedef struct Moteur_HandleTypeDef
{
    TIM_HandleTypeDef *pwm_timer; /**< Timer instance generating the PWM signal. */
    uint32_t channel;             /**< Timer channel driving this motor. */
    char direction;               /**< Current direction, one of MOTEUR_AVANCER/RECULER/STOP. */
    int vitesse;                  /**< Current commanded speed (signed, arbitrary unit). */
} Moteur_HandleTypeDef;

/**
 * @brief Differential-drive robot built from two motors.
 * @note  Initialize exclusively through Robot_Init(); do not construct in
 *        place, since the internal mutex must be created before any other
 *        field is meaningful.
 */
typedef struct Robotdef
{
    char direction;                             /**< Current direction, one of MOTEUR_AVANCER/RECULER/STOP. */
    float vitesse;                              /**< Linear speed of the robot. */
    float omega;                                /**< Angular speed of the robot (rad/s). */
    float theta;                                /**< Current heading angle. */
    uint8_t mode;                               /**< Behaviour mode: 0 = "cat", 1 = "mouse".
                                                      @note Single-byte flag, read/written from several tasks
                                                      without the mutex below by design: on Cortex-M, aligned
                                                      byte accesses are atomic, and mode changes only need to be
                                                      eventually consistent, not synchronized with motor commands. */
    struct Moteur_HandleTypeDef *moteur_droite; /**< Right motor. */
    struct Moteur_HandleTypeDef *moteur_gauche; /**< Left motor. */
    SemaphoreHandle_t lock;                     /**< Mutex protecting direction/vitesse/omega/theta and the motor commands below. */
} h_Robot;

/**
 * @brief Bind a motor structure to its timer/channel and reset its state.
 * @param[out] moteur  Motor instance to initialize. Must not be NULL.
 * @param[in]  timer   Timer instance to use for the PWM signal. Must not be NULL.
 * @param[in]  channel Timer channel (e.g. TIM_CHANNEL_1) driving this motor.
 * @retval ROBOT_OK Success. @retval ROBOT_ERROR_NULL_PARAM @p moteur or @p timer is NULL.
 */
robot_status_t Moteur_init(Moteur_HandleTypeDef *moteur, TIM_HandleTypeDef *timer, uint32_t channel);

/**
 * @brief Set the motor speed and direction from a single signed value.
 * @param[in,out] moteur Motor instance. Must not be NULL.
 * @param[in]     speed  Signed speed; sign selects direction, magnitude sets the duty cycle.
 * @retval ROBOT_OK Success. @retval ROBOT_ERROR_NULL_PARAM @p moteur is NULL.
 */
robot_status_t Moteur_setSpeed(Moteur_HandleTypeDef *moteur, int speed);

/**
 * @brief Force a motor direction (starts/stops the relevant PWM output(s)).
 * @param[in,out] moteur    Motor instance. Must not be NULL.
 * @param[in]     direction One of MOTEUR_AVANCER, MOTEUR_RECULER, MOTEUR_STOP.
 * @retval ROBOT_OK Success. @retval ROBOT_ERROR_NULL_PARAM @p moteur is NULL.
 */
robot_status_t Moteur_setDirection(Moteur_HandleTypeDef *moteur, char direction);

/** @brief Start a motor forward.
 *  @param[in,out] moteur Motor instance. Must not be NULL.
 *  @retval ROBOT_OK Success. @retval ROBOT_ERROR_NULL_PARAM @p moteur is NULL. */
robot_status_t Moteur_start(Moteur_HandleTypeDef *moteur);

/** @brief Stop (brake) a motor.
 *  @param[in,out] moteur Motor instance. Must not be NULL.
 *  @retval ROBOT_OK Success. @retval ROBOT_ERROR_NULL_PARAM @p moteur is NULL. */
robot_status_t Moteur_stop(Moteur_HandleTypeDef *moteur);

/** @brief Start a motor backward.
 *  @param[in,out] moteur Motor instance. Must not be NULL.
 *  @retval ROBOT_OK Success. @retval ROBOT_ERROR_NULL_PARAM @p moteur is NULL. */
robot_status_t Moteur_recule(Moteur_HandleTypeDef *moteur);

/**
 * @brief Bind the two motors to a robot instance, create its mutex and reset
 *        its odometry/mode.
 * @param[out] robot    Robot instance to initialize. Must not be NULL.
 * @param[in]  moteurD  Right motor instance. Must not be NULL.
 * @param[in]  moteurG  Left motor instance. Must not be NULL.
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_NULL_PARAM One of the parameters is NULL.
 * @retval ROBOT_ERROR Mutex creation failed (heap exhausted).
 */
robot_status_t Robot_Init(h_Robot *robot, Moteur_HandleTypeDef *moteurD, Moteur_HandleTypeDef *moteurG);

/**
 * @brief Drive the robot forward at its default cruise speed.
 * @param[in,out] robot Robot instance, previously initialized with Robot_Init(). Must not be NULL.
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p robot is NULL.
 * @retval ROBOT_ERROR_TIMEOUT Could not acquire the robot's mutex in time.
 */
robot_status_t Robot_Start(h_Robot *robot);

/**
 * @brief Stop both motors.
 * @param[in,out] robot Robot instance. Must not be NULL.
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p robot is NULL.
 * @retval ROBOT_ERROR_TIMEOUT Could not acquire the robot's mutex in time.
 */
robot_status_t Robot_Stop(h_Robot *robot);

/**
 * @brief Drive the robot backward at its default cruise speed.
 * @param[in,out] robot Robot instance. Must not be NULL.
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p robot is NULL.
 * @retval ROBOT_ERROR_TIMEOUT Could not acquire the robot's mutex in time.
 */
robot_status_t Robot_Recule(h_Robot *robot);

/**
 * @brief Turn the robot to a target heading, then resume forward motion.
 *
 * @details Computes an angular speed command from the heading error, applies
 *          it to both wheels for a short settling delay (::HAL_Delay), then
 *          switches back to straight-line cruise speed.
 *
 * @param[in,out] robot Robot instance. Must not be NULL.
 * @param[in]     angle Target heading, in the same unit as @c robot->theta.
 *
 * @retval ROBOT_OK Success.
 * @retval ROBOT_ERROR_NULL_PARAM @p robot is NULL.
 * @retval ROBOT_ERROR_TIMEOUT Could not acquire the robot's mutex in time.
 *
 * @warning This function blocks for ~200 ms via HAL_Delay() while holding
 *          the robot's mutex; avoid calling it from a time-critical context,
 *          and expect other Robot_*() calls to block for that long.
 */
robot_status_t Robot_setAngle(h_Robot *robot, float angle);

#ifdef __cplusplus
}
#endif

#endif /* MOTEUR_H */
