/**
  ******************************************************************************
  * @file    servo.c
  * @brief   SG90 Servo Steering Controller Implementation for STM32F446RE
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Hardware Pinout & Timer:
  * - PA6 : TIM3_CH1 (PWM 50 Hz, ARR=19999, PSC=83) -> SG90 Servo Signal
  *
  * Coordinate & Angle Convention:
  * - Negative angle (< 0): Turn Left  (-45.0 deg to 0.0 deg)
  * - Zero angle     (0.0): Straight Ahead (Nominal 1500 us)
  * - Positive angle (> 0): Turn Right (0.0 deg to +45.0 deg)
  *
  ******************************************************************************
  */

#include "servo.h"
#include <math.h>

/* External TIM3 handle defined in Core/Src/main.c */
extern TIM_HandleTypeDef htim3;

/* Module private state variables */
static volatile Servo_State_t s_state             = SERVO_STATE_UNINIT;
static volatile uint16_t      s_min_pulse_us      = SERVO_DEFAULT_MIN_US;
static volatile uint16_t      s_center_pulse_us   = SERVO_DEFAULT_CENTER_US;
static volatile uint16_t      s_max_pulse_us      = SERVO_DEFAULT_MAX_US;

static volatile float         s_max_angle_deg     = SERVO_DEFAULT_MAX_ANGLE_DEG;
static volatile float         s_slew_rate_deg_s   = SERVO_DEFAULT_SLEW_RATE_DEG_S;
static volatile bool          s_inverted          = false;

static volatile float         s_target_angle_deg  = 0.0f;
static volatile float         s_current_angle_deg = 0.0f;
static volatile uint16_t      s_target_pulse_us   = SERVO_DEFAULT_CENTER_US;
static volatile uint16_t      s_current_pulse_us  = SERVO_DEFAULT_CENTER_US;

static volatile uint32_t      s_last_process_tick = 0U;

/* ========================================================================== */
/* Private Helper Functions                                                   */
/* ========================================================================== */

/**
  * @brief  Convert logical angle in degrees to pulse width in microseconds
  *         taking into account direction inversion and asymmetrical limits.
  */
static uint16_t Servo_AngleToPulse(float angle_deg)
{
    /* Clamp angle strictly within [-s_max_angle_deg, +s_max_angle_deg] */
    if (angle_deg < -s_max_angle_deg)
    {
        angle_deg = -s_max_angle_deg;
    }
    else if (angle_deg > s_max_angle_deg)
    {
        angle_deg = s_max_angle_deg;
    }

    /* Apply inversion if configured */
    float effective_angle = s_inverted ? -angle_deg : angle_deg;

    float pulse_calc;
    if (effective_angle >= 0.0f)
    {
        /* Right steering / Center: map [0.0, max_angle] -> [center_us, max_us] */
        float ratio = (s_max_angle_deg > 0.0f) ? (effective_angle / s_max_angle_deg) : 0.0f;
        pulse_calc = (float)s_center_pulse_us + ratio * (float)(s_max_pulse_us - s_center_pulse_us);
    }
    else
    {
        /* Left steering: map [-max_angle, 0.0) -> [min_us, center_us) */
        float ratio = (s_max_angle_deg > 0.0f) ? ((-effective_angle) / s_max_angle_deg) : 0.0f;
        pulse_calc = (float)s_center_pulse_us - ratio * (float)(s_center_pulse_us - s_min_pulse_us);
    }

    /* Strict hardware boundary clamp */
    if (pulse_calc < (float)s_min_pulse_us)
    {
        pulse_calc = (float)s_min_pulse_us;
    }
    else if (pulse_calc > (float)s_max_pulse_us)
    {
        pulse_calc = (float)s_max_pulse_us;
    }

    return (uint16_t)(pulse_calc + 0.5f);
}

/**
  * @brief  Convert pulse width in microseconds back to logical angle in degrees.
  */
static float Servo_PulseToAngle(uint16_t pulse_us)
{
    if (pulse_us < s_min_pulse_us)
    {
        pulse_us = s_min_pulse_us;
    }
    else if (pulse_us > s_max_pulse_us)
    {
        pulse_us = s_max_pulse_us;
    }

    float effective_angle;
    if (pulse_us >= s_center_pulse_us)
    {
        if (s_max_pulse_us == s_center_pulse_us)
        {
            effective_angle = 0.0f;
        }
        else
        {
            float ratio = (float)(pulse_us - s_center_pulse_us) / (float)(s_max_pulse_us - s_center_pulse_us);
            effective_angle = ratio * s_max_angle_deg;
        }
    }
    else
    {
        if (s_center_pulse_us == s_min_pulse_us)
        {
            effective_angle = 0.0f;
        }
        else
        {
            float ratio = (float)(s_center_pulse_us - pulse_us) / (float)(s_center_pulse_us - s_min_pulse_us);
            effective_angle = -ratio * s_max_angle_deg;
        }
    }

    return s_inverted ? -effective_angle : effective_angle;
}

/* ========================================================================== */
/* Lifecycle & Hardware Control Implementation                                */
/* ========================================================================== */

Servo_Status_t Servo_Init(void)
{
    /* Safe default calibration */
    s_min_pulse_us      = SERVO_DEFAULT_MIN_US;
    s_center_pulse_us   = SERVO_DEFAULT_CENTER_US;
    s_max_pulse_us      = SERVO_DEFAULT_MAX_US;
    s_max_angle_deg     = SERVO_DEFAULT_MAX_ANGLE_DEG;
    s_slew_rate_deg_s   = SERVO_DEFAULT_SLEW_RATE_DEG_S;
    s_inverted          = false;

    s_target_angle_deg  = 0.0f;
    s_current_angle_deg = 0.0f;
    s_target_pulse_us   = SERVO_DEFAULT_CENTER_US;
    s_current_pulse_us  = SERVO_DEFAULT_CENTER_US;

    s_last_process_tick = HAL_GetTick();

    /* Make sure PWM generation is stopped at power-up */
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
    TIM3->CCR1 = SERVO_DEFAULT_CENTER_US;

    s_state = SERVO_STATE_DISABLED;
    return SERVO_STATUS_OK;
}

Servo_Status_t Servo_Enable(void)
{
    if (s_state == SERVO_STATE_UNINIT)
    {
        return SERVO_STATUS_NOT_INITIALIZED;
    }

    /* Preload target pulse into compare register */
    TIM3->CCR1 = s_current_pulse_us;

    /* Start PWM generation on TIM3_CH1 */
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
    {
        s_state = SERVO_STATE_ERROR;
        return SERVO_STATUS_ERROR;
    }

    s_state = SERVO_STATE_ENABLED;
    return SERVO_STATUS_OK;
}

Servo_Status_t Servo_Disable(void)
{
    if (s_state == SERVO_STATE_UNINIT)
    {
        return SERVO_STATUS_NOT_INITIALIZED;
    }

    /* Stop PWM signal to relax servo motor holding torque */
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);

    s_state = SERVO_STATE_DISABLED;
    return SERVO_STATUS_OK;
}

bool Servo_IsEnabled(void)
{
    return (s_state == SERVO_STATE_ENABLED);
}

Servo_State_t Servo_GetState(void)
{
    return s_state;
}

/* ========================================================================== */
/* Steering Angle & Pulse Control Implementation                              */
/* ========================================================================== */

Servo_Status_t Servo_SetAngle(float angle_deg)
{
    if (s_state == SERVO_STATE_UNINIT)
    {
        return SERVO_STATUS_NOT_INITIALIZED;
    }

    /* Clamp commanded angle within allowable maximum range */
    if (angle_deg < -s_max_angle_deg)
    {
        angle_deg = -s_max_angle_deg;
    }
    else if (angle_deg > s_max_angle_deg)
    {
        angle_deg = s_max_angle_deg;
    }

    s_target_angle_deg = angle_deg;
    s_target_pulse_us  = Servo_AngleToPulse(angle_deg);

    return SERVO_STATUS_OK;
}

Servo_Status_t Servo_SetPulseWidth(uint16_t pulse_us)
{
    if (s_state == SERVO_STATE_UNINIT)
    {
        return SERVO_STATUS_NOT_INITIALIZED;
    }

    /* Reject invalid parameters exceeding absolute hardware limits */
    if (pulse_us < SERVO_ABSOLUTE_MIN_US || pulse_us > SERVO_ABSOLUTE_MAX_US)
    {
        return SERVO_STATUS_INVALID_PARAM;
    }

    /* Clamp strictly within configured calibration range */
    if (pulse_us < s_min_pulse_us)
    {
        pulse_us = s_min_pulse_us;
    }
    else if (pulse_us > s_max_pulse_us)
    {
        pulse_us = s_max_pulse_us;
    }

    s_target_pulse_us  = pulse_us;
    s_target_angle_deg = Servo_PulseToAngle(pulse_us);

    return SERVO_STATUS_OK;
}

Servo_Status_t Servo_Center(void)
{
    return Servo_SetAngle(0.0f);
}

float Servo_GetAngle(void)
{
    return s_current_angle_deg;
}

float Servo_GetTargetAngle(void)
{
    return s_target_angle_deg;
}

uint16_t Servo_GetPulseWidth(void)
{
    return s_current_pulse_us;
}

uint16_t Servo_GetTargetPulseWidth(void)
{
    return s_target_pulse_us;
}

/* ========================================================================== */
/* Calibration & Configuration Implementation                                 */
/* ========================================================================== */

Servo_Status_t Servo_SetLimits(uint16_t min_us, uint16_t center_us, uint16_t max_us)
{
    /* Require: SERVO_ABSOLUTE_MIN_US <= min < center < max <= SERVO_ABSOLUTE_MAX_US */
    if (min_us < SERVO_ABSOLUTE_MIN_US ||
        max_us > SERVO_ABSOLUTE_MAX_US ||
        min_us >= center_us ||
        center_us >= max_us)
    {
        return SERVO_STATUS_INVALID_PARAM;
    }

    s_min_pulse_us    = min_us;
    s_center_pulse_us = center_us;
    s_max_pulse_us    = max_us;

    /* Recompute target and current pulse width under new limits */
    s_target_pulse_us  = Servo_AngleToPulse(s_target_angle_deg);
    s_current_pulse_us = Servo_AngleToPulse(s_current_angle_deg);

    if (s_state == SERVO_STATE_ENABLED)
    {
        TIM3->CCR1 = s_current_pulse_us;
    }

    return SERVO_STATUS_OK;
}

Servo_Status_t Servo_GetLimits(uint16_t *min_us, uint16_t *center_us, uint16_t *max_us)
{
    if (min_us != NULL)
    {
        *min_us = s_min_pulse_us;
    }
    if (center_us != NULL)
    {
        *center_us = s_center_pulse_us;
    }
    if (max_us != NULL)
    {
        *max_us = s_max_pulse_us;
    }
    return SERVO_STATUS_OK;
}

Servo_Status_t Servo_SetMaxAngle(float max_angle_deg)
{
    if (max_angle_deg < SERVO_MIN_MAX_ANGLE_DEG || max_angle_deg > SERVO_MAX_MAX_ANGLE_DEG)
    {
        return SERVO_STATUS_INVALID_PARAM;
    }

    s_max_angle_deg = max_angle_deg;

    /* Recompute pulses */
    s_target_pulse_us  = Servo_AngleToPulse(s_target_angle_deg);
    s_current_pulse_us = Servo_AngleToPulse(s_current_angle_deg);

    if (s_state == SERVO_STATE_ENABLED)
    {
        TIM3->CCR1 = s_current_pulse_us;
    }

    return SERVO_STATUS_OK;
}

float Servo_GetMaxAngle(void)
{
    return s_max_angle_deg;
}

Servo_Status_t Servo_SetInverted(bool inverted)
{
    s_inverted = inverted;

    /* Recompute target and current pulse width */
    s_target_pulse_us  = Servo_AngleToPulse(s_target_angle_deg);
    s_current_pulse_us = Servo_AngleToPulse(s_current_angle_deg);

    if (s_state == SERVO_STATE_ENABLED)
    {
        TIM3->CCR1 = s_current_pulse_us;
    }

    return SERVO_STATUS_OK;
}

bool Servo_IsInverted(void)
{
    return s_inverted;
}

Servo_Status_t Servo_SetSlewRate(float deg_per_sec)
{
    if (deg_per_sec < SERVO_MIN_SLEW_RATE_DEG_S || deg_per_sec > SERVO_MAX_SLEW_RATE_DEG_S)
    {
        return SERVO_STATUS_INVALID_PARAM;
    }

    s_slew_rate_deg_s = deg_per_sec;
    return SERVO_STATUS_OK;
}

float Servo_GetSlewRate(void)
{
    return s_slew_rate_deg_s;
}

/* ========================================================================== */
/* Real-Time Processing Loop Implementation                                   */
/* ========================================================================== */

Servo_Status_t Servo_Process(float dt_sec)
{
    if (s_state == SERVO_STATE_UNINIT)
    {
        return SERVO_STATUS_NOT_INITIALIZED;
    }

    /* Handle automatic dt from SysTick if 0.0f passed */
    if (dt_sec <= 0.0f)
    {
        uint32_t now = HAL_GetTick();
        uint32_t elapsed_ms = now - s_last_process_tick;
        if (elapsed_ms == 0U)
        {
            return SERVO_STATUS_OK; /* Sub-millisecond call, nothing to advance */
        }
        dt_sec = (float)elapsed_ms * 0.001f;
        s_last_process_tick = now;
    }
    else
    {
        s_last_process_tick = HAL_GetTick();
    }

    /* Sanity clamp on dt to prevent large timing lag from causing a sudden leap */
    if (dt_sec > 0.100f)
    {
        dt_sec = 0.100f;
    }

    /* Calculate maximum allowable angular step */
    float max_delta = s_slew_rate_deg_s * dt_sec;
    float error = s_target_angle_deg - s_current_angle_deg;

    if (fabsf(error) <= max_delta)
    {
        s_current_angle_deg = s_target_angle_deg;
    }
    else if (error > 0.0f)
    {
        s_current_angle_deg += max_delta;
    }
    else
    {
        s_current_angle_deg -= max_delta;
    }

    /* Compute current instantaneous pulse width */
    s_current_pulse_us = Servo_AngleToPulse(s_current_angle_deg);

    /* Update TIM3 compare register if PWM generation is active */
    if (s_state == SERVO_STATE_ENABLED)
    {
        TIM3->CCR1 = s_current_pulse_us;
    }

    return SERVO_STATUS_OK;
}

