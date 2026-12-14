/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   Quadrature Encoder Driver & Kinematics Implementation for STM32F446RE
  *          Smart Car System - Project DOAN2 (Task 02.1 Review)
  ******************************************************************************
  * @attention
  *
  * Hardware Interface:
  * - PA0 : TIM2_CH1 -> Encoder Phase A
  * - PA1 : TIM2_CH2 -> Encoder Phase B
  * - TIM2 configured in 32-bit Quadrature Encoder Mode TI12 (4X edge resolution)
  * - TIM6 configured as 10 ms (100 Hz) timebase for periodic sampling
  *
  * Safety Protocols Enforced:
  * 1. Hardware 32-bit counter TIM2 free-runs without software clearing,
  *    eliminating race conditions and pulse loss during reads.
  * 2. Wraparound is naturally handled by unsigned 32-bit subtraction cast to int32_t.
  * 3. Temporal filter for standstill: delta=0 in a single cycle does NOT confirm
  *    stationary. Requires >=5 consecutive samples (50ms) AND |RPM| < 2.0.
  * 4. Dynamic dt validation & Stale watchdog:
  *    - If dt > 50ms (timing lag / missed cycles), state is marked INVALID,
  *      stationary confirmation is REFUSED, and consecutive zero samples are reset.
  *    - If Encoder_Update() has not been called for >50ms, Encoder_IsStationary()
  *      returns 0 (UNCONFIRMED / STALE) to prevent unsafe motor reversal.
  * 5. Total distance accumulated in 64-bit integer to prevent overflow on long journeys.
  * 6. Calibrated CPR accurately maps to motor output shaft via pulley ratio:
  *    CPR_motor = (Total_Encoder_Counts * 0.8) / N_wheel_revs.
  *
  ******************************************************************************
  */

#include "encoder.h"
#include <math.h>

/* External hardware handle defined in Core/Src/main.c */
extern TIM_HandleTypeDef htim2;

/* Module private state variables */
static volatile bool                      s_is_initialized             = false;
static volatile bool                      s_is_started                 = false;
static volatile uint32_t                  s_last_raw_cnt               = 0U;
static volatile int64_t                   s_total_counts               = 0LL;
static volatile int32_t                   s_last_delta                 = 0;
static volatile float                     s_motor_rpm                  = 0.0f;
static volatile float                     s_wheel_speed_mps            = 0.0f;
static volatile float                     s_distance_meters            = 0.0f;
static volatile Encoder_Direction_t       s_direction                  = ENCODER_DIR_STANDSTILL;
static volatile Encoder_StationaryState_t s_stationary_state           = ENCODER_STATUS_UNINIT;
static volatile uint8_t                   s_consecutive_zero_samples   = 0U;
static volatile uint32_t                  s_last_update_tick           = 0U;

/* Configurable calibration and drivetrain parameters (full double precision internally) */
static double s_cpr              = ENCODER_THEORETICAL_CPR;
static double s_gear_ratio       = (ENCODER_DRIVING_PULLEY_TEETH / ENCODER_DRIVEN_PULLEY_TEETH);
static double s_wheel_diameter   = 0.065;
static double s_empirical_factor = 1.0;

/* ========================================================================== */
/* Public Control API Implementation                                          */
/* ========================================================================== */

Encoder_Status_t Encoder_Init(void)
{
    s_is_started               = false;
    s_last_raw_cnt             = 0U;
    s_total_counts             = 0LL;
    s_last_delta               = 0;
    s_motor_rpm                = 0.0f;
    s_wheel_speed_mps          = 0.0f;
    s_distance_meters          = 0.0f;
    s_direction                = ENCODER_DIR_STANDSTILL;
    s_stationary_state         = ENCODER_STATUS_UNINIT;
    s_consecutive_zero_samples = 0U;
    s_last_update_tick         = 0U;

    s_is_initialized           = true;
    return ENCODER_OK;
}

Encoder_Status_t Encoder_Start(void)
{
    if (!s_is_initialized)
    {
        Encoder_Init();
    }

    /* Start TIM2 in Quadrature Encoder mode */
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
    {
        return ENCODER_ERR_UNINIT;
    }

    /* Sample initial counter value */
    s_last_raw_cnt             = TIM2->CNT;
    s_last_update_tick         = HAL_GetTick();
    s_stationary_state         = ENCODER_STATUS_MOVING; /* Assume moving until proven stationary */
    s_consecutive_zero_samples = 0U;
    s_is_started               = true;

    return ENCODER_OK;
}

Encoder_Status_t Encoder_Stop(void)
{
    if (s_is_started)
    {
        HAL_TIM_Encoder_Stop(&htim2, TIM_CHANNEL_ALL);
        s_is_started       = false;
        s_stationary_state = ENCODER_STATUS_UNINIT;
    }
    return ENCODER_OK;
}

void Encoder_Update(float dt_seconds)
{
    if (!s_is_started || !s_is_initialized)
    {
        return;
    }

    uint32_t now_tick = HAL_GetTick();

    /* 1. Read hardware 32-bit counter atomically without resetting it */
    uint32_t current_cnt = TIM2->CNT;

    /* 2. Compute signed 32-bit difference (handles wraparound seamlessly) */
    int32_t delta = (int32_t)(current_cnt - s_last_raw_cnt);
    s_last_raw_cnt = current_cnt;
    s_last_delta   = delta;

    /* 3. Accumulate total pulse counts (never lose pulses) */
    s_total_counts += (int64_t)delta;
    s_last_update_tick = now_tick;

    /* 4. Validate dt_seconds against timing jitter and system lag */
    if (dt_seconds < ENCODER_MIN_DT_SECONDS)
    {
        /* dt too small (< 1ms); skip velocity calculation this cycle */
        return;
    }

    if (dt_seconds > ENCODER_MAX_DT_SECONDS)
    {
        /* System lagged significantly (> 50ms without update)!
         * Cannot trust velocity or standstill estimation during lag.
         * Invalidate stationary state to protect against false direction reversal. */
        s_stationary_state         = ENCODER_STATUS_INVALID;
        s_consecutive_zero_samples = 0U;
        
        /* Clamp dt for distance calculations */
        dt_seconds = ENCODER_MAX_DT_SECONDS;
    }

    /* 5. Calculate raw & filtered motor RPM */
    /* Formula: RPM = (delta / CPR) * (60.0 / dt) */
    float raw_rpm = 0.0f;
    if (s_cpr > 0.0)
    {
        raw_rpm = (float)(((double)delta / s_cpr) * (60.0 / (double)dt_seconds));
    }

    /* 1st-order IIR low-pass filter (alpha = 0.4f) to suppress quantization noise */
    s_motor_rpm = (0.4f * raw_rpm) + (0.6f * s_motor_rpm);

    /* 6. Calculate linear wheel speed (m/s) and cumulative distance (m) via single authoritative scale */
    float meters_per_tick = Encoder_GetMetersPerTick();
    float raw_speed_mps = ((float)delta * meters_per_tick) / dt_seconds;
    s_wheel_speed_mps = (0.4f * raw_speed_mps) + (0.6f * s_wheel_speed_mps);
    s_distance_meters = Encoder_TicksToMeters(s_total_counts);

    /* 7. Determine direction of rotation */
    if (delta > 0)
    {
        s_direction = ENCODER_DIR_FORWARD;
    }
    else if (delta < 0)
    {
        s_direction = ENCODER_DIR_REVERSE;
    }

    /* 8. Temporal Filter for Standstill Detection */
    if (delta != 0)
    {
        s_consecutive_zero_samples = 0U;
        s_stationary_state         = ENCODER_STATUS_MOVING;
    }
    else
    {
        if (s_consecutive_zero_samples < 255U)
        {
            s_consecutive_zero_samples++;
        }

        float abs_rpm = (s_motor_rpm < 0.0f) ? -s_motor_rpm : s_motor_rpm;

        /* Must observe zero delta for >= ENCODER_STATIONARY_MIN_SAMPLES AND RPM below threshold */
        if (s_consecutive_zero_samples >= ENCODER_STATIONARY_MIN_SAMPLES &&
            abs_rpm < ENCODER_STATIONARY_RPM_THRESH)
        {
            s_stationary_state = ENCODER_STATUS_STATIONARY;
            s_motor_rpm        = 0.0f;
            s_wheel_speed_mps  = 0.0f;
            s_direction        = ENCODER_DIR_STANDSTILL;
        }
    }
}

int64_t Encoder_GetCount(void)
{
    return s_total_counts;
}

int32_t Encoder_GetDeltaCount(void)
{
    return s_last_delta;
}

float Encoder_GetRPM(void)
{
    return s_motor_rpm;
}

float Encoder_GetWheelSpeed(void)
{
    return s_wheel_speed_mps;
}

float Encoder_GetDistance(void)
{
    return s_distance_meters;
}

Encoder_Direction_t Encoder_GetDirection(void)
{
    return s_direction;
}

uint8_t Encoder_IsStationary(void)
{
    if (!s_is_started || !s_is_initialized)
    {
        return 0U;
    }

    /* Stale feedback watchdog: If sampling has stopped, reject stationary */
    uint32_t age_ms = HAL_GetTick() - s_last_update_tick;
    if (age_ms > ENCODER_MAX_SAMPLE_AGE_MS)
    {
        return 0U;
    }

    return (s_stationary_state == ENCODER_STATUS_STATIONARY) ? 1U : 0U;
}

Encoder_StationaryState_t Encoder_GetStationaryState(void)
{
    if (!s_is_started || !s_is_initialized)
    {
        return ENCODER_STATUS_UNINIT;
    }

    uint32_t age_ms = HAL_GetTick() - s_last_update_tick;
    if (age_ms > ENCODER_MAX_SAMPLE_AGE_MS)
    {
        return ENCODER_STATUS_INVALID;
    }

    return s_stationary_state;
}

uint8_t Encoder_IsFeedbackValid(void)
{
    if (!s_is_started || !s_is_initialized)
    {
        return 0U;
    }

    uint32_t age_ms = HAL_GetTick() - s_last_update_tick;
    if (age_ms > ENCODER_MAX_SAMPLE_AGE_MS || s_stationary_state == ENCODER_STATUS_INVALID)
    {
        return 0U;
    }

    return 1U;
}

void Encoder_ResetDistance(void)
{
    s_total_counts    = 0LL;
    s_distance_meters = 0.0f;
}

/* ========================================================================== */
/* Calibration & Parameter Configuration API Implementation                   */
/* ========================================================================== */

float Encoder_CalculateCPR(int64_t total_pulses, float wheel_revs)
{
    if (wheel_revs <= 0.0f || total_pulses <= 0LL)
    {
        return 0.0f;
    }

    /* Motor revs = wheel_revs / gear_ratio = wheel_revs / 0.8 = wheel_revs * 1.25
     * CPR_motor = total_pulses / motor_revs = (total_pulses * gear_ratio) / wheel_revs */
    return ((float)total_pulses * s_gear_ratio) / wheel_revs;
}

void Encoder_SetCPR(float cpr)
{
    if (cpr > 0.0f)
    {
        s_cpr = (double)cpr;
    }
}

float Encoder_GetCPR(void)
{
    return (float)s_cpr;
}

void Encoder_SetGearRatio(float ratio)
{
    if (ratio > 0.0f)
    {
        s_gear_ratio = (double)ratio;
    }
}

void Encoder_SetWheelDiameter(float diameter_m)
{
    if (diameter_m > 0.0f)
    {
        s_wheel_diameter = (double)diameter_m;
    }
}

void Encoder_SetEmpiricalFactor(float factor)
{
    if (factor > 0.0f && isfinite(factor))
    {
        s_empirical_factor = (double)factor;
    }
}

float Encoder_GetEmpiricalFactor(void)
{
    return (float)s_empirical_factor;
}

double Encoder_GetTheoreticalMetersPerTick(void)
{
    if (s_cpr <= 0.0 || s_gear_ratio <= 0.0 || s_wheel_diameter <= 0.0)
    {
        return 0.0;
    }
    return (ENCODER_PI_D * s_wheel_diameter * s_gear_ratio) / s_cpr;
}

float Encoder_GetMetersPerTick(void)
{
    double theoretical = Encoder_GetTheoreticalMetersPerTick();
    if (theoretical <= 0.0 || s_empirical_factor <= 0.0)
    {
        return 0.0f;
    }
    return (float)(theoretical * s_empirical_factor);
}

float Encoder_TicksToMeters(int64_t delta_ticks)
{
    double mpt = Encoder_GetTheoreticalMetersPerTick() * s_empirical_factor;
    return (float)((double)delta_ticks * mpt);
}

int32_t Encoder_TicksToDistanceMm(int64_t delta_ticks)
{
    int64_t abs_ticks = (delta_ticks >= 0LL) ? delta_ticks : -delta_ticks;
    double mpt = Encoder_GetTheoreticalMetersPerTick() * s_empirical_factor;
    return (int32_t)llround((double)abs_ticks * mpt * 1000.0);
}

uint32_t Encoder_DistanceMmToTicks(uint32_t distance_mm)
{
    double mpt = Encoder_GetTheoreticalMetersPerTick() * s_empirical_factor;
    if (mpt <= 0.0) return 0U;
    double ticks = ((double)distance_mm / 1000.0) / mpt;
    if (ticks < 0.0) return 0U;
    return (uint32_t)llround(ticks);
}

float Encoder_CalculateMetersPerTick(float physical_distance_m, int64_t delta_ticks)
{
    int64_t abs_ticks = (delta_ticks >= 0LL) ? delta_ticks : -delta_ticks;
    if (physical_distance_m <= 0.0f || abs_ticks == 0LL)
    {
        return 0.0f;
    }
    return physical_distance_m / (float)abs_ticks;
}
