/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   Quadrature Encoder Driver & Kinematics Header for STM32F446RE
  *          Smart Car System - Project DOAN2 (Task 02.1 Review)
  ******************************************************************************
  * @attention
  *
  * Hardware Interface:
  * - PA0 : TIM2_CH1 -> Encoder Phase A
  * - PA1 : TIM2_CH2 -> Encoder Phase B
  * - Timer: TIM2 (32-bit hardware counter in Encoder Mode TI12 - 4X Decoding)
  * - Digital Filter: IC1Filter = 6, IC2Filter = 6
  *
  * Drivetrain Kinematics:
  * - Motor: JGB37-520 12V 333RPM with rear-shaft magnetic quadrature encoder
  * - Pulley Transmission: Motor Pulley = 16T, Wheel Pulley = 20T
  *   Gear ratio i = N_motor / N_wheel = 16 / 20 = 0.8
  *   (Wheel turns at 0.8x motor output shaft speed: rev_wheel = rev_motor * 0.8)
  *   (Motor turns at 1.25x wheel axle speed: rev_motor = rev_wheel / 0.8 = rev_wheel * 1.25)
  * - Rear Wheel Diameter: D = 65 mm (0.065 m) -> Circumference C = pi * D ~ 204.204 mm
  *
  * CPR (Counts Per Revolution) Definitions & Calibration:
  * 1. CPR_rotor: Quadrature counts on rotor shaft before internal gearbox (11 PPR * 4 = 44 counts/rev).
  * 2. CPR_motor (s_cpr): Counts per revolution of the motor output shaft (after internal gearbox).
  *    Default provisional value: 330.0 counts/rev.
  * 3. CPR_wheel: Counts per revolution of the driven wheel axle:
  *    CPR_wheel = CPR_motor / 0.8 = 1.25 * CPR_motor.
  *
  * Calibration Formula:
  * - When rotating the wheel by N_wheel revolutions (e.g. 10 revs):
  *   Motor output shaft rotates: N_motor = N_wheel / 0.8 = N_wheel * 1.25 revs (12.5 revs for 10 wheel revs).
  *   CPR_motor = (Total_Encoder_Counts * 0.8) / N_wheel
  *   For 10 wheel revs: CPR_motor = (Total_Encoder_Counts * 0.8) / 10.0
  *
  ******************************************************************************
  */

#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ========================================================================== */
/* Default Kinematic & Calibration Constants                                  */
/* ========================================================================== */

/* Authoritative theoretical mechanical model (JGB37-520 12V 333RPM):
 * - Rotor encoder: 11 PPR, internal gearbox: 30:1, STM32 TIM2 quadrature TI12: x4 => 1320 CPR at motor output shaft.
 * - External pulley transmission: 16T driving / 20T driven = 0.8.
 * - Wheel diameter: 65 mm (0.065 m) => circumference = PI * 0.065 m.
 * - Empirical calibration factor starts at 1.0 (kept separate from theoretical hardware CPR).
 * - calibration_confirmed remains false until multi-point ground measurements validate the model. */
#define ENCODER_ROTOR_PPR               11.0
#define ENCODER_GEARBOX_RATIO           30.0
#define ENCODER_QUADRATURE_MULT         4.0
#define ENCODER_THEORETICAL_CPR         (ENCODER_ROTOR_PPR * ENCODER_GEARBOX_RATIO * ENCODER_QUADRATURE_MULT)
#define ENCODER_DRIVING_PULLEY_TEETH    16.0
#define ENCODER_DRIVEN_PULLEY_TEETH     20.0
#define ENCODER_DEFAULT_CPR             ((float)ENCODER_THEORETICAL_CPR) /* 1320.0f counts/rev at gearbox output */
#define ENCODER_DEFAULT_GEAR_RATIO      ((float)(ENCODER_DRIVING_PULLEY_TEETH / ENCODER_DRIVEN_PULLEY_TEETH)) /* 0.8f */
#define ENCODER_DEFAULT_WHEEL_DIAMETER  0.065f  /*!< Rear wheel diameter in meters (65 mm) */
#define ENCODER_DEFAULT_EMPIRICAL_FACTOR 1.0f   /*!< Empirical multiplier (1.0 until multi-point ground calibration) */
#define ENCODER_PI_D                    3.14159265358979323846
#define ENCODER_PI                      3.14159265358979323846f
#define ENCODER_NOMINAL_MOTOR_RPM       333.0
#define ENCODER_THEORETICAL_NOMINAL_MPS ((ENCODER_NOMINAL_MOTOR_RPM / 60.0) * (ENCODER_DRIVING_PULLEY_TEETH / ENCODER_DRIVEN_PULLEY_TEETH) * ENCODER_PI_D * 0.065)

/* Timing & Safety Thresholds */
#define ENCODER_MIN_DT_SECONDS          0.001f  /*!< Minimum valid sample period (1 ms) */
#define ENCODER_MAX_DT_SECONDS          0.050f  /*!< Maximum allowable sample period before lag is flagged (50 ms) */
#define ENCODER_MAX_SAMPLE_AGE_MS       50U     /*!< Maximum allowable age before feedback is declared STALE */

/* Stationary Detection Filter Constants */
#define ENCODER_STATIONARY_MIN_SAMPLES  5U      /*!< Consecutive zero-delta samples required (50 ms @ 100Hz) */
#define ENCODER_STATIONARY_RPM_THRESH   2.0f    /*!< RPM threshold below which motor is considered stopped */

/**
  * @brief Encoder stationary observation state
  */
typedef enum {
    ENCODER_STATUS_UNINIT = 0,  /*!< Module not yet initialized or started */
    ENCODER_STATUS_MOVING,      /*!< Shaft in motion (delta != 0 or RPM > threshold) */
    ENCODER_STATUS_STATIONARY,  /*!< Verified stopped (zero delta for >= min samples & RPM < threshold) */
    ENCODER_STATUS_INVALID      /*!< Feedback stale, timing lag (>50ms without update), or sensor error */
} Encoder_StationaryState_t;

/**
  * @brief Measured rotation direction from quadrature decode
  */
typedef enum {
    ENCODER_DIR_STANDSTILL = 0, /*!< Motor shaft stationary */
    ENCODER_DIR_FORWARD,        /*!< Positive count increments (Forward) */
    ENCODER_DIR_REVERSE         /*!< Negative count increments (Reverse) */
} Encoder_Direction_t;

/**
  * @brief Encoder module return status codes
  */
typedef enum {
    ENCODER_OK = 0,             /*!< Success */
    ENCODER_ERR_UNINIT,         /*!< Module uninitialized */
    ENCODER_ERR_PARAM,          /*!< Invalid parameter (e.g. CPR <= 0) */
    ENCODER_ERR_STALE           /*!< Sample feedback timeout */
} Encoder_Status_t;

/* ========================================================================== */
/* Public Control API Prototypes                                              */
/* ========================================================================== */

/**
  * @brief  Initialize the encoder module data structures and kinematics.
  * @retval Encoder_Status_t
  */
Encoder_Status_t Encoder_Init(void);

/**
  * @brief  Start hardware TIM2 encoder counter.
  * @retval Encoder_Status_t
  */
Encoder_Status_t Encoder_Start(void);

/**
  * @brief  Stop hardware TIM2 encoder counter.
  * @retval Encoder_Status_t
  */
Encoder_Status_t Encoder_Stop(void);

/**
  * @brief  Periodic update function called every control cycle.
  *         Calculates delta ticks, motor RPM, wheel speed, distance, and stationary state.
  * @param  dt_seconds: Actual measured elapsed time since last call in seconds.
  *         If dt_seconds > ENCODER_MAX_DT_SECONDS (50ms), marks sample as INVALID/LAG
  *         and refuses stationary confirmation until timing stabilizes.
  */
void Encoder_Update(float dt_seconds);

/**
  * @brief  Get 64-bit total accumulated signed encoder counts since reset.
  * @retval int64_t
  */
int64_t Encoder_GetCount(void);

/**
  * @brief  Get signed pulse delta measured in the most recent update window.
  * @retval int32_t
  */
int32_t Encoder_GetDeltaCount(void);

/**
  * @brief  Get motor output shaft speed in RPM (signed: positive=forward, negative=reverse).
  * @retval float
  */
float Encoder_GetRPM(void);

/**
  * @brief  Get linear vehicle ground speed in meters per second (m/s).
  * @retval float
  */
float Encoder_GetWheelSpeed(void);

/**
  * @brief  Get cumulative distance traveled in meters (m) since reset.
  * @retval float
  */
float Encoder_GetDistance(void);

/**
  * @brief  Get measured rotation direction.
  * @retval Encoder_Direction_t
  */
Encoder_Direction_t Encoder_GetDirection(void);

/**
  * @brief  Check if motor shaft is confirmed stationary with temporal filtering.
  * @note   Returns 0 if feedback is stale (>50ms), timing lagged, uninitialized, or decelerating.
  * @retval uint8_t: 1 = Confirmed stationary, 0 = Moving / Unconfirmed / Stale / Invalid.
  */
uint8_t Encoder_IsStationary(void);

/**
  * @brief  Get full stationary state enumeration.
  * @retval Encoder_StationaryState_t
  */
Encoder_StationaryState_t Encoder_GetStationaryState(void);

/**
  * @brief  Check if the encoder feedback stream is healthy and currently updating.
  * @retval uint8_t: 1 = Healthy and fresh, 0 = Stale / Timed out.
  */
uint8_t Encoder_IsFeedbackValid(void);

/**
  * @brief  Reset cumulative distance and total pulse count to zero.
  */
void Encoder_ResetDistance(void);

/* ========================================================================== */
/* Calibration & Parameter Configuration API                                  */
/* ========================================================================== */

/**
  * @brief  Calculate calibrated CPR from measured wheel revolutions.
  *         Formula: CPR = (total_pulses * 0.8) / wheel_revs
  * @param  total_pulses: Total pulses measured over wheel_revs revolutions.
  * @param  wheel_revs: Number of full wheel rotations completed (e.g. 10.0f).
  * @retval float: Calibrated CPR (> 0.0f), or 0.0f if parameters invalid.
  */
float Encoder_CalculateCPR(int64_t total_pulses, float wheel_revs);

/**
  * @brief  Set calibrated counts per revolution (CPR) of the motor output shaft.
  * @param  cpr: Calibrated CPR (> 0.0f).
  */
void Encoder_SetCPR(float cpr);

/**
  * @brief  Get currently configured CPR.
  * @retval float
  */
float Encoder_GetCPR(void);

/**
  * @brief  Set transmission pulley gear ratio (N_motor / N_wheel).
  * @param  ratio: Default 0.8f (16T / 20T).
  */
void Encoder_SetGearRatio(float ratio);

/**
  * @brief  Set wheel diameter in meters.
  * @param  diameter_m: Default 0.065f (65 mm).
  */
void Encoder_SetWheelDiameter(float diameter_m);

/**
  * @brief  Set empirical calibration multiplier (separate from theoretical hardware CPR).
  * @param  factor: Default 1.0f (> 0.0f).
  */
void Encoder_SetEmpiricalFactor(float factor);

/**
  * @brief  Get currently configured empirical calibration multiplier.
  * @retval float
  */
float Encoder_GetEmpiricalFactor(void);

/**
  * @brief  Theoretical mechanical scale (meters/tick) before empirical calibration factor.
  * @retval double: theoretical meters/tick (> 0.0), or 0.0 if invalid.
  */
double Encoder_GetTheoreticalMetersPerTick(void);

/**
  * @brief  Single authoritative physical distance scale (meters per quadrature tick).
  *         meters_per_tick = theoretical_meters_per_tick * empirical_calibration_factor.
  * @retval float: meters/tick (> 0.0f), or 0.0f if invalid.
  */
float Encoder_GetMetersPerTick(void);

/**
  * @brief  Convert signed encoder tick delta to signed meters using the authoritative scale.
  */
float Encoder_TicksToMeters(int64_t delta_ticks);

/**
  * @brief  Convert signed encoder tick delta to non-negative rounded millimeters.
  */
int32_t Encoder_TicksToDistanceMm(int64_t delta_ticks);

/**
  * @brief  Convert target distance in millimeters to rounded encoder ticks.
  */
uint32_t Encoder_DistanceMmToTicks(uint32_t distance_mm);

/**
  * @brief  Calculate empirical meters/tick from actual ground displacement and captured encoder delta.
  */
float Encoder_CalculateMetersPerTick(float physical_distance_m, int64_t delta_ticks);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
