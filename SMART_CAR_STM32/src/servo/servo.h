/**
  ******************************************************************************
  * @file    servo.h
  * @brief   SG90 Servo Steering Controller for STM32F446RE
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Hardware Pinout & Timer Mapping:
  * - PA6 : TIM3_CH1 (PWM 50 Hz, 20 ms period, ARR=19999, PSC=83)
  *         -> SG90 Servo Signal
  * - Timer Clock: 84 MHz / 84 = 1 MHz -> 1 count = 1.0 us
  *
  * Coordinate & Angle Convention:
  * - Negative angle (< 0): Turn Left  (e.g., -45.0 deg to 0.0 deg)
  * - Zero angle     (0.0): Center / Straight Ahead (Nominal 1500 us)
  * - Positive angle (> 0): Turn Right (e.g., 0.0 deg to +45.0 deg)
  *
  * Safety Protocols Enforced:
  * 1. Cold start / Reset boots into DISABLED state (PWM stopped, no unintended pulses).
  * 2. Conservative initial calibrated travel limits: [1000 us, 2000 us].
  * 3. Slew-rate limiter prevents mechanical shock and voltage rail brownout.
  * 4. Validation of all limit calibration parameters (min < center < max).
  * 5. Configurable left/right direction inversion if mechanical linkage is inverted.
  * 6. Distinct separation between logical angle, pulse width, and hardware enable.
  *
  ******************************************************************************
  */

#ifndef SERVO_H
#define SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* Default Calibrated Limits & Parameters */
#define SERVO_DEFAULT_CENTER_US         1500U   /*!< Nominal neutral center pulse width (us) */
#define SERVO_DEFAULT_MIN_US            1000U   /*!< Conservative default left limit (us) */
#define SERVO_DEFAULT_MAX_US            2000U   /*!< Conservative default right limit (us) */
#define SERVO_ABSOLUTE_MIN_US            500U   /*!< Absolute physical pulse floor (us) */
#define SERVO_ABSOLUTE_MAX_US           2500U   /*!< Absolute physical pulse ceiling (us) */

#define SERVO_DEFAULT_MAX_ANGLE_DEG     45.0f   /*!< Default symmetrical maximum angle (+/- deg) */
#define SERVO_MIN_MAX_ANGLE_DEG         10.0f   /*!< Minimum allowable max angle range (deg) */
#define SERVO_MAX_MAX_ANGLE_DEG         90.0f   /*!< Maximum allowable max angle range (deg) */

#define SERVO_DEFAULT_SLEW_RATE_DEG_S  180.0f   /*!< Default steering slew rate (deg/s) */
#define SERVO_MIN_SLEW_RATE_DEG_S       10.0f   /*!< Minimum allowable slew rate (deg/s) */
#define SERVO_MAX_SLEW_RATE_DEG_S      720.0f   /*!< Maximum allowable slew rate (deg/s) */

/**
  * @brief Servo operational states
  */
typedef enum {
    SERVO_STATE_UNINIT = 0,     /*!< Module not initialized */
    SERVO_STATE_DISABLED,       /*!< Initialized, PWM disabled (no active holding torque) */
    SERVO_STATE_ENABLED,        /*!< PWM actively driving to target angle */
    SERVO_STATE_ERROR           /*!< Parameter error / Fault state */
} Servo_State_t;

/**
  * @brief Return status codes for Servo API
  */
typedef enum {
    SERVO_STATUS_OK = 0,
    SERVO_STATUS_ERROR,
    SERVO_STATUS_INVALID_PARAM,
    SERVO_STATUS_NOT_INITIALIZED,
    SERVO_STATUS_DISABLED
} Servo_Status_t;

/* ========================================================================== */
/* Lifecycle & Hardware Control API                                           */
/* ========================================================================== */

/**
  * @brief  Initialize the servo module with safe default limits and parameters.
  *         Leaves PWM generation disabled (quiescent).
  * @retval SERVO_STATUS_OK on success.
  */
Servo_Status_t Servo_Init(void);

/**
  * @brief  Enable PWM signal generation on PA6 (TIM3_CH1).
  *         Actively commands servo to the current position.
  * @retval SERVO_STATUS_OK on success, error if uninitialized.
  */
Servo_Status_t Servo_Enable(void);

/**
  * @brief  Disable PWM generation. Servo stops receiving pulses.
  * @retval SERVO_STATUS_OK on success.
  */
Servo_Status_t Servo_Disable(void);

/**
  * @brief  Query if the servo PWM generation is actively enabled.
  * @retval true if enabled, false otherwise.
  */
bool Servo_IsEnabled(void);

/**
  * @brief  Get current operational state of the servo module.
  * @retval Servo_State_t current state.
  */
Servo_State_t Servo_GetState(void);

/* ========================================================================== */
/* Steering Angle & Pulse Control API                                         */
/* ========================================================================== */

/**
  * @brief  Set target steering angle in degrees.
  *         Angle is clamped within [-max_angle, +max_angle].
  *         Slew rate limiting in Servo_Process will transition smoothly.
  * @param  angle_deg Logical angle (Negative: Left, 0: Center, Positive: Right).
  * @retval SERVO_STATUS_OK on success, or error code.
  */
Servo_Status_t Servo_SetAngle(float angle_deg);

/**
  * @brief  Directly set target pulse width in microseconds (bypasses angle mapping).
  *         Pulse width is strictly clamped within [min_us, max_us].
  * @param  pulse_us Pulse width in microseconds (typically 1000 - 2000 us).
  * @retval SERVO_STATUS_OK on success, or error code.
  */
Servo_Status_t Servo_SetPulseWidth(uint16_t pulse_us);

/**
  * @brief  Command servo back to center straight position (0.0 deg / center_us).
  * @retval SERVO_STATUS_OK on success.
  */
Servo_Status_t Servo_Center(void);

/**
  * @brief  Get current instantaneous smoothed steering angle in degrees.
  *         NOTE: Without a steering sensor, this is the commanded output value.
  * @retval Current angle in degrees.
  */
float Servo_GetAngle(void);

/**
  * @brief  Get commanded target angle in degrees.
  * @retval Target angle in degrees.
  */
float Servo_GetTargetAngle(void);

/**
  * @brief  Get current instantaneous pulse width in microseconds loaded into TIM3.
  * @retval Pulse width in microseconds.
  */
uint16_t Servo_GetPulseWidth(void);

/**
  * @brief  Get commanded target pulse width in microseconds.
  * @retval Target pulse width in microseconds.
  */
uint16_t Servo_GetTargetPulseWidth(void);

/* ========================================================================== */
/* Calibration & Configuration API                                            */
/* ========================================================================== */

/**
  * @brief  Calibrate physical left, center, and right pulse width limits.
  *         Requires SERVO_ABSOLUTE_MIN_US <= min_us < center_us < max_us <= SERVO_ABSOLUTE_MAX_US.
  * @param  min_us    Left extreme pulse width (us).
  * @param  center_us Neutral center pulse width (us).
  * @param  max_us    Right extreme pulse width (us).
  * @retval SERVO_STATUS_OK on success, SERVO_STATUS_INVALID_PARAM otherwise.
  */
Servo_Status_t Servo_SetLimits(uint16_t min_us, uint16_t center_us, uint16_t max_us);

/**
  * @brief  Retrieve current calibrated pulse width limits.
  * @param  min_us    Output pointer for min pulse width (may be NULL).
  * @param  center_us Output pointer for center pulse width (may be NULL).
  * @param  max_us    Output pointer for max pulse width (may be NULL).
  * @retval SERVO_STATUS_OK on success.
  */
Servo_Status_t Servo_GetLimits(uint16_t *min_us, uint16_t *center_us, uint16_t *max_us);

/**
  * @brief  Set maximum logical steering angle corresponding to extreme pulse limits.
  * @param  max_angle_deg Maximum angle in degrees (e.g., 30.0 to 45.0 deg).
  * @retval SERVO_STATUS_OK on success, SERVO_STATUS_INVALID_PARAM otherwise.
  */
Servo_Status_t Servo_SetMaxAngle(float max_angle_deg);

/**
  * @brief  Get current maximum logical steering angle.
  * @retval Max angle in degrees.
  */
float Servo_GetMaxAngle(void);

/**
  * @brief  Configure inversion of steering direction.
  *         If inverted, positive angle maps toward min_us (Left) instead of max_us.
  * @param  inverted true to invert direction, false for standard.
  * @retval SERVO_STATUS_OK on success.
  */
Servo_Status_t Servo_SetInverted(bool inverted);

/**
  * @brief  Check if steering direction is currently inverted.
  * @retval true if inverted, false otherwise.
  */
bool Servo_IsInverted(void);

/**
  * @brief  Configure maximum steering slew rate (speed limit) in degrees per second.
  * @param  deg_per_sec Maximum allowable rate of angle change (e.g. 180.0 deg/s).
  * @retval SERVO_STATUS_OK on success, SERVO_STATUS_INVALID_PARAM otherwise.
  */
Servo_Status_t Servo_SetSlewRate(float deg_per_sec);

/**
  * @brief  Get current steering slew rate in degrees per second.
  * @retval Slew rate in deg/s.
  */
float Servo_GetSlewRate(void);

/* ========================================================================== */
/* Real-Time Processing Loop                                                  */
/* ========================================================================== */

/**
  * @brief  Non-blocking periodic update function for servo motion smoothing.
  *         Advances current angle toward target angle subject to the configured slew rate.
  *         Updates TIM3 CCR1 if PWM is enabled.
  * @param  dt_sec Elapsed time in seconds since previous call (e.g. 0.010 for 10 ms).
  *                If 0.0f, time delta will be calculated automatically from SysTick.
  * @retval SERVO_STATUS_OK on success.
  */
Servo_Status_t Servo_Process(float dt_sec);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */

