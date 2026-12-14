#ifndef SPEED_CONTROLLER_H
#define SPEED_CONTROLLER_H

/**
 * Closed-loop physical velocity regulator (PI) for continuous voice motion (Group C).
 *
 * Pure logic: no HAL, no globals shared with other modules, deterministic, host-testable.
 * It converts a velocity target [m/s] + validated encoder feedback into a duty request [%].
 * The caller (vehicle.c) applies the duty through the existing Motor_* API, so direction-reversal protection,
 * the motor duty ceiling and the 200 ms command watchdog stay exactly as before.
 *
 * Gains and direction-specific feedforward are PROVISIONAL (not tuned on hardware): see SpeedController_DefaultConfig().
 */

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SPEED_STATE_IDLE = 0,       /* no velocity target; controller inactive */
    SPEED_STATE_RUNNING,        /* regulating */
    SPEED_STATE_INHIBITED       /* feedback invalid/stale or target invalid: duty forced to 0, NO fallback to open-loop PWM */
} SpeedController_State_t;

typedef enum {
    SPEED_REASON_NONE = 0,
    SPEED_REASON_ENCODER_INVALID,
    SPEED_REASON_ENCODER_STALL,     /* duty applied but wheel not turning for too long */
    SPEED_REASON_SPEED_INVALID,     /* non-finite or implausible measurement */
    SPEED_REASON_TARGET_INVALID,
    SPEED_REASON_TIMING,            /* control period missed by too much */
    SPEED_REASON_NOT_CALIBRATED
} SpeedController_Reason_t;

typedef struct {
    float kp_duty_per_mps;          /* proportional gain [% duty per m/s error] */
    float ki_duty_per_mps_s;        /* integral gain [% duty per (m/s * s)] */
    float ff_duty_per_mps;          /* feed-forward slope [% duty per m/s]; 0 disables feed-forward */
    float ff_offset_duty;           /* feed-forward intercept [% duty] applied only when target > 0 */
    float accel_mps2;               /* setpoint ramp-up limit */
    float decel_mps2;               /* setpoint ramp-down limit */
    float min_target_mps;           /* smallest accepted non-zero target */
    float max_target_mps;           /* largest accepted target */
    float sanity_limit_mps;         /* |measured| above this is an invalid measurement */
    uint8_t min_duty_pct;           /* lowest duty that overcomes friction (0 = none) */
    uint8_t max_duty_pct;           /* output saturation (<= motor ceiling) */
    uint16_t stall_ms;              /* duty >= stall_min_duty with no wheel motion for this long -> inhibit */
    uint8_t stall_min_duty_pct;
    bool calibration_confirmed;     /* false => RUNNING is refused: gains/CPR/wheel not validated on hardware */
} SpeedController_Config_t;

typedef struct {
    uint32_t now_ms;
    float measured_speed_mps;       /* signed or magnitude; magnitude is used (direction comes from the drive command) */
    bool encoder_valid;             /* Encoder_IsFeedbackValid() */
    uint8_t current_duty_pct;       /* duty currently applied by the motor driver (bumpless start of the integrator) */
    uint8_t direction;              /* 0 = generic/unspecified, 1 = CAN_FWD (LUI / MANUAL_FORWARD), 2 = CAN_REV (TIEN / MANUAL_REVERSE) */
} SpeedController_Input_t;

typedef struct {
    SpeedController_State_t state;
    SpeedController_Reason_t reason;
    uint8_t duty_pct;               /* requested duty; 0 whenever not RUNNING */
    float target_mps;               /* commanded (final) target */
    float setpoint_mps;             /* ramped setpoint actually regulated */
    float measured_mps;
    float integral_duty;
} SpeedController_Output_t;

SpeedController_Config_t SpeedController_DefaultConfig(void);
void SpeedController_Init(const SpeedController_Config_t *config);

/** Set/replace the velocity target while moving. 0 => decelerate to zero. Returns false if rejected (state unchanged). */
bool SpeedController_SetTarget(float target_mps, const SpeedController_Input_t *input);

/** Latch invalid on-wire request until explicit STOP; no prior target or PWM fallback. */
void SpeedController_RejectTarget(void);

/** Drop the target and all internal state (STOP, DISARM, fault, ESTOP, direction change, mode change, ownership loss). */
void SpeedController_Reset(void);

/** One control step; call every loop. Internally rate-limited to a fixed period. */
SpeedController_Output_t SpeedController_Process(const SpeedController_Input_t *input);

SpeedController_Output_t SpeedController_GetOutput(void);

/** True only when the active config is valid AND calibration_confirmed (VELOCITY targets can be accepted). */
bool SpeedController_IsEnabled(void);
/** True only when bounded nominal encoder-based operation is explicitly authorized (calibration_confirmed remains false). */
bool SpeedController_IsNominalBounded(void);

/** Piecewise-linear direction-specific feedforward duty (%) from verified PWM 10-100% characterization. */
float SpeedController_FeedforwardDuty(uint8_t can_dir, float speed_mps);

#if defined(SPEED_CTRL_HOST_COMMISSIONING) && !defined(__arm__) && !defined(__thumb__)
/** Bounded host-only trial; never changes production readiness and cannot be invoked on STM32. */
void SpeedController_StartHostCommissioning(uint32_t now_ms);
#endif

#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
/** Internal vehicle commissioning entry only; does not advertise readiness. */
void SpeedController_StartHardwareCommissioning(uint32_t now_ms);
#endif

#endif /* SPEED_CONTROLLER_H */
