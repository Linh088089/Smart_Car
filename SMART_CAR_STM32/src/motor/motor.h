/**
  ******************************************************************************
  * @file    motor.h
  * @brief   DRV8871 H-Bridge DC Motor Driver Header for STM32F446RE
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Hardware Pinout:
  * - PA8 : TIM1_CH1 (PWM 1 kHz, 1000 resolution steps) -> DRV8871 IN1
  * - PB10 (D6) : GPIO Output -> DRV8871 IN2
  *
  * Operational Truth Table (DRV8871):
  * - IN1=0, IN2=0 : Coast / Hi-Z (Freewheel)
  * - IN1=PWM, IN2=0 : Forward Drive (torque proportional to duty)
  * - IN1=inverted PWM, IN2=1 : Reverse Drive (torque proportional to reverse duty)
  * - IN1=1, IN2=1 : Active Dynamic Brake (low-side short to GND)
  *
  ******************************************************************************
  */

#ifndef MOTOR_H
#define MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* PWM & Duty Cycle Limits */
#define MOTOR_PWM_PERIOD_TICKS          1000U   /* TIM1 ARR (999) + 1 count */
#define MOTOR_DEFAULT_MAX_DUTY          100U    /* Application PWM ceiling (100%) */
#define MOTOR_ABSOLUTE_MAX_DUTY         100U    /* Hardware ceiling (100%) */
#define MOTOR_MIN_REVERSAL_DWELL_MS     100U    /* Mandatory dwell time before reversing */

/**
  * @brief Motor operational state machine states
  */
typedef enum {
    MOTOR_STATE_UNINIT = 0,     /*!< Module not yet initialized */
    MOTOR_STATE_COAST,          /*!< Stopped, IN1=0, IN2=0 (Freewheel / Hi-Z) */
    MOTOR_STATE_BRAKE,          /*!< Stopped, IN1=1, IN2=1 (Active low-side dynamic brake) */
    MOTOR_STATE_FORWARD,        /*!< Driving forward, IN2=0, IN1=PWM */
    MOTOR_STATE_REVERSE,        /*!< Driving reverse, IN2=1, IN1=inverted PWM */
    MOTOR_STATE_REVERSING_WAIT, /*!< Safe dead-time dwell; waiting >= 100ms & standstill */
    MOTOR_STATE_ERROR           /*!< Hardware fault / E-stop; outputs latched LOW */
} Motor_State_t;

/**
  * @brief Motor rotation direction convention
  */
typedef enum {
    MOTOR_DIR_NONE = 0,         /*!< Stopped / Idle */
    MOTOR_DIR_FWD,              /*!< Forward drive */
    MOTOR_DIR_REV               /*!< Reverse drive */
} Motor_Direction_t;

/**
  * @brief Return status codes for Motor API
  */
typedef enum {
    MOTOR_STATUS_OK = 0,                /*!< Command executed successfully */
    MOTOR_STATUS_ERROR,                 /*!< Module is in error state; command rejected */
    MOTOR_STATUS_INVALID_PARAM,         /*!< Duty cycle or parameter out of bounds */
    MOTOR_STATUS_NOT_INITIALIZED,       /*!< Motor_Init has not been called */
    MOTOR_STATUS_BUSY_REVERSING,        /*!< Direction reversal initiated; in dwell wait */
    MOTOR_STATUS_STATIONARY_REQUIRED    /*!< Standstill confirmation pending */
} Motor_Status_t;

/* ========================================================================== */
/* Public Control API                                                         */
/* ========================================================================== */

/**
  * @brief  Initialize the DRV8871 motor control module.
  *         Forces PA8 and PB10 to LOW (Coast) and resets state machine.
  * @retval Motor_Status_t (MOTOR_STATUS_OK on success)
  */
Motor_Status_t Motor_Init(void);

/**
  * @brief  Command motor forward with specified duty cycle percentage.
  * @param  duty: Target duty cycle [0 .. 100%].
  *         Duty = 0 safely coasts the motor.
  *         If currently moving reverse, enters mandatory dwell coast state.
  * @retval Motor_Status_t
  */
Motor_Status_t Motor_Forward(uint8_t duty);

/**
  * @brief  Command motor reverse with specified duty cycle percentage.
  * @param  duty: Target duty cycle [0 .. 100%].
  *         Duty = 0 safely coasts the motor.
  *         If currently moving forward, enters mandatory dwell coast state.
  * @retval Motor_Status_t
  */
Motor_Status_t Motor_Reverse(uint8_t duty);

/**
  * @brief  Stop motor by entering Coast / Freewheel mode (IN1=0, IN2=0).
  *         Cancels any pending reversal.
  * @retval Motor_Status_t
  */
Motor_Status_t Motor_Stop(void);

/**
  * @brief  Apply active low-side dynamic brake (IN1=1, IN2=1).
  * @retval Motor_Status_t
  */
Motor_Status_t Motor_Brake(void);

/**
  * @brief  Set duty cycle maintaining current direction (or default forward).
  * @param  duty: Target duty cycle [0 .. 100%].
  * @retval Motor_Status_t
  */
Motor_Status_t Motor_SetDuty(uint8_t duty);

/**
  * @brief  Get the current motor operational state.
  * @retval Motor_State_t
  */
Motor_State_t Motor_GetState(void);

/**
  * @brief  Get currently applied duty cycle [0 .. 100%].
  * @retval uint8_t
  */
uint8_t Motor_GetCurrentDuty(void);

/**
  * @brief  Get current motor direction.
  * @retval Motor_Direction_t
  */
Motor_Direction_t Motor_GetCurrentDirection(void);

/* ========================================================================== */
/* Safety & Limits Configuration                                              */
/* ========================================================================== */

/**
  * @brief  Set max allowable duty cycle clamp (default 60% for bench testing).
  * @param  max_duty: Clamp limit [1 .. 100%].
  */
void Motor_SetMaxDutyLimit(uint8_t max_duty);

/**
  * @brief  Get current max allowable duty cycle clamp.
  * @retval uint8_t
  */
uint8_t Motor_GetMaxDutyLimit(void);

/**
  * @brief  Provide standstill confirmation from encoder/velocity estimator.
  *         Mandatory for completing direction reversal in closed-loop mode.
  * @param  stationary_confirmed: 1 = shaft confirmed stopped, 0 = in motion/unknown.
  */
void Motor_SetStationaryFeedback(uint8_t stationary_confirmed);

/**
  * @brief  Explicit manual override for open-loop bench testing without encoder.
  * @warning Only use for controlled bench tests! Never use in automated production.
  * @param  allow_override: 1 = allow timeout-based bench reversal, 0 = strict encoder required.
  */
void Motor_SetStandstillManualOverride(uint8_t allow_override);

/**
  * @brief  Check whether a direction reversal is currently pending in dwell wait.
  * @retval 1 if reversal pending, 0 otherwise.
  */
uint8_t Motor_IsReversalPending(void);

/**
  * @brief  Non-blocking periodic state machine processing.
  *         Must be called from main while(1) loop or periodic task (e.g. 10ms).
  */
void Motor_Process(void);

/**
  * @brief  Trigger emergency fault state. Forces hardware coast and latches error.
  */
void Motor_Fault(void);

/**
  * @brief  Clear emergency fault state and return to Coast mode.
  */
void Motor_ClearFault(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */

