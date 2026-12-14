#ifndef DISTANCE_CONTROLLER_H
#define DISTANCE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DISTANCE_STATE_IDLE = 0,
    DISTANCE_STATE_ACCEPTED,
    DISTANCE_STATE_RUNNING,
    DISTANCE_STATE_COMPLETED,
    DISTANCE_STATE_CANCELLED,
    DISTANCE_STATE_FAULT
} DistanceController_State_t;

typedef enum {
    DISTANCE_REASON_NONE = 0,
    DISTANCE_REASON_NOT_CALIBRATED,
    DISTANCE_REASON_BUSY,
    DISTANCE_REASON_INVALID_PARAM,
    DISTANCE_REASON_NOT_READY,
    DISTANCE_REASON_ENCODER_INVALID,
    DISTANCE_REASON_CAN_DISCONNECTED,
    DISTANCE_REASON_SERVO_NOT_CENTERED,
    DISTANCE_REASON_SAFETY_FAULT,
    DISTANCE_REASON_LEASE_TIMEOUT,
    DISTANCE_REASON_ENCODER_STALE,
    DISTANCE_REASON_ENCODER_STALL,
    DISTANCE_REASON_WRONG_DIRECTION,
    DISTANCE_REASON_OVERTIME,
    DISTANCE_REASON_TIMING,
    DISTANCE_REASON_SPEED_INVALID,
    DISTANCE_REASON_MOTOR_ERROR,
    DISTANCE_REASON_CANCELLED,
    DISTANCE_REASON_STOP_REQUEST,
    DISTANCE_REASON_DISARM_REQUEST,
    DISTANCE_REASON_ESTOP
} DistanceController_Reason_t;

typedef struct {
    float meters_per_tick; /* Single authoritative physical distance scale from Encoder_GetMetersPerTick() */
    float cpr;
    float gear_ratio;
    float wheel_diameter_m;
    float kp_duty_per_mps;
    float ki_duty_per_mps_s;
    float acceleration_mps2;
    float deceleration_mps2;
    float coast_decel_mps2; /* Effective coasting deceleration parameter for velocity-dependent motor cutoff */
    uint16_t max_distance_mm;
    uint16_t min_speed_mms;
    uint16_t max_speed_mms;
    uint16_t lease_timeout_ms;
    uint32_t max_runtime_ms; /* Absolute finite upper bound (e.g. 120000 ms for 5.00 m @ 0.07 m/s) */
    uint8_t max_duty_pct;
    bool calibration_confirmed;
} DistanceController_Config_t;

typedef enum {
    DISTANCE_CTRL_MODE_VELOCITY = 0,
    DISTANCE_CTRL_MODE_PWM = 1
} DistanceController_ControlMode_t;

typedef struct {
    uint8_t sequence;
    uint8_t direction; /* 1 forward, 2 reverse */
    DistanceController_ControlMode_t control_mode;
    uint8_t target_duty_pct; /* 10..100 in PWM mode */
    int16_t steer_angle_ddeg;
    uint32_t rx_tick_ms;
    uint32_t distance_mm;
    uint32_t speed_mms; /* 500..3000 in VELOCITY mode */
} DistanceController_Command_t;

typedef struct {
    uint32_t now_ms;
    int64_t encoder_ticks;
    float measured_speed_mps;
    bool encoder_valid;
    bool encoder_stationary;
    bool can_connected;
    bool vehicle_ready;
    bool start_permitted;
    bool servo_centered;
    bool safety_clear;
    bool motor_healthy;
    bool lease_present;
    uint8_t lease_command_sequence;
    uint8_t lease_counter;
    uint32_t lease_rx_tick_ms;
} DistanceController_Input_t;

typedef struct {
    DistanceController_State_t state;
    DistanceController_Reason_t reason;
    uint8_t direction;
    uint8_t duty_pct;
    uint16_t progress_permille;
    int16_t measured_speed_mms;
    uint32_t target_ticks;
    uint32_t runtime_ms;
    bool cutoff_latched;
} DistanceController_Output_t;

typedef struct {
    uint32_t target_mm;
    uint8_t cfg_pwm_pct;
    uint8_t peak_pwm_pct;
    int32_t cutoff_vel_mms;
    int32_t rem_at_cutoff_mm;
    bool cutoff_captured;
} DistanceController_Diag_t;

DistanceController_Config_t DistanceController_DefaultConfig(void);
void DistanceController_Init(const DistanceController_Config_t *config);
typedef enum {
    DISTANCE_SPEED_UPD_NONE = 0,
    DISTANCE_SPEED_UPD_NOT_ACTIVE = 1,
    DISTANCE_SPEED_UPD_SEQ_MISMATCH = 2,
    DISTANCE_SPEED_UPD_CUTOFF_LATCHED = 3,
    DISTANCE_SPEED_UPD_INVALID_PARAM = 4,
    DISTANCE_SPEED_UPD_STOPPING_BOUNDARY = 5,
    DISTANCE_SPEED_UPD_NOT_CALIBRATED = 6
} DistanceController_SpeedReject_t;

bool DistanceController_Accept(const DistanceController_Command_t *command,
                               const DistanceController_Input_t *input);
bool DistanceController_UpdateSpeed(uint8_t sequence,
                                    DistanceController_ControlMode_t mode,
                                    uint8_t duty_pct,
                                    uint16_t speed_mms,
                                    const DistanceController_Input_t *input,
                                    DistanceController_SpeedReject_t *out_reject_reason);
DistanceController_Command_t DistanceController_GetActiveCommand(void);
uint32_t DistanceController_GetMissionMaxRuntimeMs(void);
DistanceController_Output_t DistanceController_Process(const DistanceController_Input_t *input);
void DistanceController_Cancel(void);
void DistanceController_CancelWithReason(DistanceController_Reason_t reason);
void DistanceController_Abort(DistanceController_Reason_t reason);
DistanceController_Output_t DistanceController_GetOutput(void);
DistanceController_Diag_t DistanceController_GetDiag(void);
bool DistanceController_IsNominalBounded(void);

#endif
