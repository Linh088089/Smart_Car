#include "distance_controller.h"
#include "../encoder/encoder.h"
#include "../speed/speed_controller.h"
#include "../../../shared/velocity_envelope.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
#define CONTROL_PERIOD_MS 10U
#define ENCODER_STALL_MS 1500U
#define ENCODER_STALL_MIN_DUTY_PCT 10U
#define ENCODER_START_GRACE_MS 1000U
#define ENCODER_DIRECTION_TOLERANCE_TICKS 2LL
#define PWM_DECEL_MIN_DRIVE_DUTY_PCT 14U
#define MIN_CUTOFF_MARGIN_M 0.012f
#define MAX_CUTOFF_MARGIN_M 0.150f
#define MAX_CUTOFF_TARGET_FRACTION 0.35f
#define DEFAULT_COAST_DECEL_MPS2 0.70f
#define CONTROL_LATENCY_S 0.025f
#define SPEED_SANITY_LIMIT_MPS 1.50f

static DistanceController_Config_t s_config;
static DistanceController_Output_t s_output;
static DistanceController_Command_t s_command;
static DistanceController_Diag_t s_diag;
static int64_t s_start_ticks;
static int64_t s_last_progress_ticks;
static uint32_t s_accept_tick;
static uint32_t s_last_control_tick;
static uint32_t s_last_motion_tick;
static uint32_t s_last_lease_tick;
static uint8_t s_last_lease_counter;
static bool s_have_lease_counter;
static bool s_sequence_initialized;
static uint8_t s_last_command_sequence;
static float s_ramped_speed_mps;
static float s_integral_duty;
static bool s_cutoff_latched;
static uint32_t s_mission_max_runtime_ms;

/* Signed delta handles 1-ms SysTick advance between caller HAL_GetTick() and CAN RX ISR without uint32 underflow. */
static uint32_t elapsed(uint32_t now, uint32_t then)
{
    int32_t diff = (int32_t)(now - then);
    return diff < 0 ? 0U : (uint32_t)diff;
}

DistanceController_Config_t DistanceController_DefaultConfig(void)
{
    DistanceController_Config_t config = {
        .meters_per_tick = (float)((ENCODER_PI_D * (double)ENCODER_DEFAULT_WHEEL_DIAMETER * (double)ENCODER_DEFAULT_GEAR_RATIO) / (double)ENCODER_DEFAULT_CPR),
        .cpr = ENCODER_DEFAULT_CPR,
        .gear_ratio = ENCODER_DEFAULT_GEAR_RATIO,
        .wheel_diameter_m = ENCODER_DEFAULT_WHEEL_DIAMETER,
        /* Aligned with theoretical 1320 CPR Group C SpeedController gains & envelope; calibration_confirmed stays false until multi-point ground verification. */
        .kp_duty_per_mps = 50.0f,
        .ki_duty_per_mps_s = 40.0f,
        .acceleration_mps2 = 0.35f,
        .deceleration_mps2 = 0.45f,
        .coast_decel_mps2 = DEFAULT_COAST_DECEL_MPS2,
        .max_distance_mm = 5000U,
        .min_speed_mms = 70U,
        .max_speed_mms = 900U,
        .lease_timeout_ms = 150U,
        .max_runtime_ms = 120000U,
        .max_duty_pct = 95U,
        .calibration_confirmed = false
    };
    return config;
}

bool DistanceController_IsNominalBounded(void)
{
#if defined(SPEED_CTRL_NOMINAL_BOUNDED) && (SPEED_CTRL_NOMINAL_BOUNDED != 0)
    return !s_config.calibration_confirmed;
#else
    return false;
#endif
}

void DistanceController_Init(const DistanceController_Config_t *config)
{
    memset(&s_output, 0, sizeof(s_output));
    memset(&s_command, 0, sizeof(s_command));
    memset(&s_diag, 0, sizeof(s_diag));
    s_config = config ? *config : DistanceController_DefaultConfig();
    if (!isfinite(s_config.coast_decel_mps2) || s_config.coast_decel_mps2 <= 0.0f) {
        s_config.coast_decel_mps2 = DEFAULT_COAST_DECEL_MPS2;
    }
    s_output.state = DISTANCE_STATE_IDLE;
    s_output.reason = DISTANCE_REASON_NONE;
    s_start_ticks = 0;
    s_last_progress_ticks = 0;
    s_accept_tick = 0U;
    s_last_control_tick = 0U;
    s_last_motion_tick = 0U;
    s_last_lease_tick = 0U;
    s_last_lease_counter = 0U;
    s_have_lease_counter = false;
    s_sequence_initialized = false;
    s_last_command_sequence = 0U;
    s_ramped_speed_mps = 0.0f;
    s_integral_duty = 0.0f;
    s_cutoff_latched = false;
    s_mission_max_runtime_ms = s_config.max_runtime_ms;
}

static DistanceController_Reason_t check_preconditions(const DistanceController_Input_t *input,
                                                        bool require_stationary)
{
    if (!s_config.calibration_confirmed && !DistanceController_IsNominalBounded())
        return DISTANCE_REASON_NOT_CALIBRATED;
    if (!input->can_connected) return DISTANCE_REASON_CAN_DISCONNECTED;
    if (!input->vehicle_ready) return DISTANCE_REASON_NOT_READY;
    if (!input->encoder_valid) return DISTANCE_REASON_ENCODER_INVALID;
    if (require_stationary && (!input->start_permitted || !input->encoder_stationary))
        return DISTANCE_REASON_NOT_READY;
    if (!input->servo_centered) return DISTANCE_REASON_SERVO_NOT_CENTERED;
    if (!input->safety_clear) return DISTANCE_REASON_SAFETY_FAULT;
    if (!input->motor_healthy) return DISTANCE_REASON_MOTOR_ERROR;
    return DISTANCE_REASON_NONE;
}

static void set_terminal(DistanceController_State_t state, DistanceController_Reason_t reason)
{
    s_output.state = state;
    s_output.reason = reason;
    s_output.duty_pct = 0U;
    s_output.cutoff_latched = s_cutoff_latched;
    s_ramped_speed_mps = 0.0f;
    s_integral_duty = 0.0f;
}

bool DistanceController_Accept(const DistanceController_Command_t *command,
                               const DistanceController_Input_t *input)
{
    if (!command || !input) return false;
    if (s_output.state == DISTANCE_STATE_ACCEPTED || s_output.state == DISTANCE_STATE_RUNNING) {
        s_output.reason = DISTANCE_REASON_BUSY;
        return false;
    }
    DistanceController_Reason_t precondition = check_preconditions(input, true);
    if (precondition != DISTANCE_REASON_NONE) {
        s_output.reason = precondition;
        return false;
    }
    const bool is_pwm = (command->control_mode == DISTANCE_CTRL_MODE_PWM);
    const bool is_vel = (command->control_mode == DISTANCE_CTRL_MODE_VELOCITY);
    if (elapsed(input->now_ms, command->rx_tick_ms) > 200U ||
        (command->direction != 1U && command->direction != 2U) ||
        (!is_pwm && !is_vel) ||
        command->steer_angle_ddeg < -350 || command->steer_angle_ddeg > 350 ||
        command->distance_mm < 100U ||
        command->distance_mm > s_config.max_distance_mm ||
        (is_vel && (command->speed_mms < s_config.min_speed_mms ||
                    command->speed_mms > s_config.max_speed_mms ||
                    !VelocityEnvelope_Contains(VelocityEnvelope_Limits(command->direction), (uint16_t)(command->speed_mms / 10U)))) ||
        (is_pwm && (command->target_duty_pct < 10U || command->target_duty_pct > 100U)) ||
        !isfinite(s_config.meters_per_tick) || s_config.meters_per_tick <= 0.0f ||
        s_config.cpr <= 0.0f ||
        s_config.gear_ratio <= 0.0f || s_config.wheel_diameter_m <= 0.0f ||
        !isfinite(s_config.acceleration_mps2) || s_config.acceleration_mps2 <= 0.0f ||
        !isfinite(s_config.deceleration_mps2) || s_config.deceleration_mps2 <= 0.0f ||
        !isfinite(s_config.kp_duty_per_mps) || s_config.kp_duty_per_mps < 0.0f ||
        !isfinite(s_config.ki_duty_per_mps_s) || s_config.ki_duty_per_mps_s < 0.0f ||
        s_config.max_duty_pct == 0U || s_config.max_duty_pct > 95U ||
        s_config.lease_timeout_ms == 0U || s_config.lease_timeout_ms > 200U) {
        s_output.reason = DISTANCE_REASON_INVALID_PARAM;
        return false;
    }
    if (s_sequence_initialized) {
        uint8_t delta = (uint8_t)(command->sequence - s_last_command_sequence);
        if (delta == 0U || delta >= 128U) {
            s_output.reason = DISTANCE_REASON_INVALID_PARAM;
            return false;
        }
    }
    const float meters_per_tick = s_config.meters_per_tick;
    if (!isfinite(meters_per_tick) || meters_per_tick <= 0.0f) {
        s_output.reason = DISTANCE_REASON_INVALID_PARAM;
        return false;
    }
    float ticks_float = ((float)command->distance_mm / 1000.0f) / meters_per_tick;
    if (!isfinite(ticks_float) || ticks_float < 1.0f || ticks_float > 100000000.0f) {
        s_output.reason = DISTANCE_REASON_INVALID_PARAM;
        return false;
    }
    /* Target-dependent bounded mission runtime budget (accounts for distance, velocity/PWM,
     * accel/decel ramps, startup + stationary confirmation, safety margin, and absolute cap). */
    uint32_t mission_runtime_budget = s_config.max_runtime_ms;
    if (is_vel) {
        const float v_mps = (float)command->speed_mms / 1000.0f;
        const float nominal_ms = ((float)command->distance_mm / (float)command->speed_mms) * 1000.0f;
        const float ramp_ms = ((v_mps / s_config.acceleration_mps2) + (v_mps / s_config.deceleration_mps2)) * 1000.0f;
        const float budget_f = nominal_ms * 1.25f + ramp_ms + 4000.0f;
        if (!isfinite(budget_f) || budget_f > (float)s_config.max_runtime_ms) {
            s_output.reason = DISTANCE_REASON_INVALID_PARAM;
            return false;
        }
        mission_runtime_budget = (uint32_t)(budget_f + 0.5f);
    } else {
        const float est_v_mps = fmaxf(0.06f, 0.006f * (float)command->target_duty_pct);
        const float nominal_ms = ((float)command->distance_mm / (est_v_mps * 1000.0f)) * 1000.0f;
        float budget_f = nominal_ms * 1.35f + 5000.0f;
        if (budget_f < 10000.0f) budget_f = 10000.0f;
        if (budget_f > (float)s_config.max_runtime_ms) budget_f = (float)s_config.max_runtime_ms;
        mission_runtime_budget = (uint32_t)(budget_f + 0.5f);
    }

    s_command = *command;
    s_mission_max_runtime_ms = mission_runtime_budget;
    memset(&s_diag, 0, sizeof(s_diag));
    s_diag.target_mm = command->distance_mm;
    s_diag.cfg_pwm_pct = is_pwm ? command->target_duty_pct : 0U;
    s_start_ticks = input->encoder_ticks;
    s_last_progress_ticks = input->encoder_ticks;
    s_accept_tick = input->now_ms;
    s_last_control_tick = input->now_ms;
    s_last_motion_tick = input->now_ms;
    s_last_lease_tick = 0U;
    s_last_lease_counter = 0U;
    s_have_lease_counter = false;
    s_sequence_initialized = true;
    s_last_command_sequence = command->sequence;
    s_ramped_speed_mps = 0.0f;
    s_integral_duty = 0.0f;
    s_cutoff_latched = false;
    s_output.state = DISTANCE_STATE_ACCEPTED;
    s_output.reason = DISTANCE_REASON_NONE;
    s_output.direction = command->direction;
    s_output.duty_pct = 0U;
    s_output.progress_permille = 0U;
    s_output.measured_speed_mms = 0;
    s_output.target_ticks = (uint32_t)(ticks_float + 0.5f);
    s_output.runtime_ms = 0U;
    s_output.cutoff_latched = false;
    return true;
}

static void consume_lease(const DistanceController_Input_t *input)
{
    if (!input->lease_present || input->lease_command_sequence != s_command.sequence) return;
    if (!s_have_lease_counter) {
        s_have_lease_counter = true;
        s_last_lease_counter = input->lease_counter;
        s_last_lease_tick = input->lease_rx_tick_ms;
        return;
    }
    uint8_t delta = (uint8_t)(input->lease_counter - s_last_lease_counter);
    if (delta > 0U && delta < 128U) {
        s_last_lease_counter = input->lease_counter;
        s_last_lease_tick = input->lease_rx_tick_ms;
    }
}

DistanceController_Output_t DistanceController_Process(const DistanceController_Input_t *input)
{
    if (!input) return s_output;
    if (s_output.state != DISTANCE_STATE_ACCEPTED && s_output.state != DISTANCE_STATE_RUNNING) return s_output;

    DistanceController_Reason_t precondition = check_preconditions(input, false);
    if (precondition != DISTANCE_REASON_NONE) {
        set_terminal(DISTANCE_STATE_FAULT, precondition);
        return s_output;
    }
    consume_lease(input);
    if (s_have_lease_counter && elapsed(input->now_ms, s_last_lease_tick) >= s_config.lease_timeout_ms) {
        set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_LEASE_TIMEOUT);
        return s_output;
    }
    if (!s_have_lease_counter && elapsed(input->now_ms, s_accept_tick) >= s_config.lease_timeout_ms) {
        set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_LEASE_TIMEOUT);
        return s_output;
    }

    uint32_t dt_ms = elapsed(input->now_ms, s_last_control_tick);
    if (dt_ms < CONTROL_PERIOD_MS) return s_output;
    if (dt_ms > 120U) {
        set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_TIMING);
        return s_output;
    }
    uint32_t clamped_dt_ms = dt_ms > 50U ? 50U : dt_ms;
    s_last_control_tick = input->now_ms;
    s_output.runtime_ms = elapsed(input->now_ms, s_accept_tick);
    if (s_output.runtime_ms > s_mission_max_runtime_ms) {
        set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_OVERTIME);
        return s_output;
    }
    if (!isfinite(input->measured_speed_mps) || fabsf(input->measured_speed_mps) > SPEED_SANITY_LIMIT_MPS) {
        set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_SPEED_INVALID);
        return s_output;
    }

    /* Hardware mapping: CAN dir=2 (Motor_Reverse = physical FORWARD) -> ticks increase, speed > 0;
     * CAN dir=1 (Motor_Forward = physical REVERSE) -> ticks decrease, speed < 0. */
    const bool ticks_increase = (s_command.direction == 2U);
    uint64_t progress_ticks = 0U;
    if (ticks_increase) {
        if (input->encoder_ticks < s_start_ticks) {
            uint64_t wrong_ticks = (uint64_t)s_start_ticks - (uint64_t)input->encoder_ticks;
            if (wrong_ticks > (uint64_t)ENCODER_DIRECTION_TOLERANCE_TICKS) {
                set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_WRONG_DIRECTION);
                return s_output;
            }
        } else {
            progress_ticks = (uint64_t)input->encoder_ticks - (uint64_t)s_start_ticks;
        }
    } else {
        if (input->encoder_ticks > s_start_ticks) {
            uint64_t wrong_ticks = (uint64_t)input->encoder_ticks - (uint64_t)s_start_ticks;
            if (wrong_ticks > (uint64_t)ENCODER_DIRECTION_TOLERANCE_TICKS) {
                set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_WRONG_DIRECTION);
                return s_output;
            }
        } else {
            progress_ticks = (uint64_t)s_start_ticks - (uint64_t)input->encoder_ticks;
        }
    }
    if (progress_ticks > (uint64_t)s_output.target_ticks) {
        /* Overshoot still completes once the wheel has stopped. */
        progress_ticks = (uint64_t)s_output.target_ticks;
    }
    if (input->encoder_ticks != s_last_progress_ticks) {
        s_last_progress_ticks = input->encoder_ticks;
        s_last_motion_tick = input->now_ms;
    } else if (s_output.state == DISTANCE_STATE_RUNNING &&
               s_output.duty_pct >= ENCODER_STALL_MIN_DUTY_PCT &&
               elapsed(input->now_ms, s_accept_tick) >= ENCODER_START_GRACE_MS &&
               elapsed(input->now_ms, s_last_motion_tick) > ENCODER_STALL_MS) {
        set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_ENCODER_STALL);
        return s_output;
    }

    if (progress_ticks >= (uint64_t)s_output.target_ticks) {
        if (!s_cutoff_latched) {
            s_cutoff_latched = true;
            s_diag.cutoff_captured = true;
            s_diag.cutoff_vel_mms = (int32_t)lroundf(input->measured_speed_mps * 1000.0f);
            s_diag.rem_at_cutoff_mm = 0;
        }
        s_output.progress_permille = 1000U;
        s_output.measured_speed_mms = (int16_t)(input->measured_speed_mps * 1000.0f);
        s_output.duty_pct = 0U;
        s_output.cutoff_latched = true;
        s_ramped_speed_mps = 0.0f;
        s_integral_duty = 0.0f;
        if (input->encoder_stationary && fabsf(input->measured_speed_mps) <= 0.02f)
            set_terminal(DISTANCE_STATE_COMPLETED, DISTANCE_REASON_NONE);
        else
            s_output.state = DISTANCE_STATE_RUNNING;
        return s_output;
    }

    s_output.state = DISTANCE_STATE_RUNNING;
    const float meters_per_tick = s_config.meters_per_tick;
    float remaining_m = (float)((uint64_t)s_output.target_ticks - progress_ticks) * meters_per_tick;
    if (remaining_m < 0.0f) remaining_m = 0.0f;
    float target_m = (float)s_command.distance_mm / 1000.0f;
    float cruise_mps = (float)s_command.speed_mms / 1000.0f;
    float stopping_speed = sqrtf(2.0f * s_config.deceleration_mps2 * remaining_m);
    float profile_speed = fminf(cruise_mps, stopping_speed);
    float measured_along = input->measured_speed_mps * (ticks_increase ? 1.0f : -1.0f);
    if (measured_along < -0.05f) {
        set_terminal(DISTANCE_STATE_FAULT, DISTANCE_REASON_WRONG_DIRECTION);
        return s_output;
    }

    /* Bounded velocity-dependent coasting cutoff: d_stop = v^2 / (2 * a_coast) + v * t_lat.
     * Once latched, PWM stays strictly 0 (no restart, no oscillation) until confirmed stationary. */
    const float v_pos = fmaxf(0.0f, measured_along);
    const float a_coast = (s_config.coast_decel_mps2 > 0.0f) ? s_config.coast_decel_mps2 : DEFAULT_COAST_DECEL_MPS2;
    float est_braking_m = (v_pos * v_pos) / (2.0f * a_coast) + v_pos * CONTROL_LATENCY_S;
    float max_cutoff_m = fminf(MAX_CUTOFF_MARGIN_M, target_m * MAX_CUTOFF_TARGET_FRACTION);
    float cutoff_m = fmaxf(MIN_CUTOFF_MARGIN_M, fminf(max_cutoff_m, est_braking_m));
    const bool allow_cutoff = (progress_ticks > 0U) || (remaining_m <= MIN_CUTOFF_MARGIN_M);
    if (!s_cutoff_latched && allow_cutoff && remaining_m <= cutoff_m) {
        s_cutoff_latched = true;
        s_diag.cutoff_captured = true;
        s_diag.cutoff_vel_mms = (int32_t)lroundf(measured_along * 1000.0f);
        s_diag.rem_at_cutoff_mm = (int32_t)lroundf(remaining_m * 1000.0f);
    }

    if (s_cutoff_latched) {
        s_output.duty_pct = 0U;
        s_output.cutoff_latched = true;
        s_ramped_speed_mps = 0.0f;
        s_integral_duty = 0.0f;
        s_output.measured_speed_mms = (int16_t)(input->measured_speed_mps * 1000.0f);
        uint16_t permille = (uint16_t)fminf(1000.0f,
            fmaxf(0.0f, ((float)progress_ticks * 1000.0f) / (float)s_output.target_ticks));
        if (input->encoder_stationary && fabsf(input->measured_speed_mps) <= 0.02f) {
            s_output.progress_permille = permille;
            set_terminal(DISTANCE_STATE_COMPLETED, DISTANCE_REASON_NONE);
            return s_output;
        }
        s_output.progress_permille = permille < 1000U ? permille : 999U;
        return s_output;
    }

    uint8_t duty = 0U;
    if (s_command.control_mode == DISTANCE_CTRL_MODE_PWM) {
        float target_duty = (float)s_command.target_duty_pct;
        if (measured_along > stopping_speed && measured_along > 0.08f) {
            float scale = fminf(1.0f, fmaxf(0.0f, stopping_speed / measured_along));
            target_duty *= scale;
            float min_floor = fminf((float)s_command.target_duty_pct, (float)PWM_DECEL_MIN_DRIVE_DUTY_PCT);
            if (target_duty < min_floor) target_duty = min_floor;
        }
        int rounded = (int)(target_duty + 0.5f);
        if (rounded < 0) rounded = 0;
        if (rounded > 100) rounded = 100;
        duty = (uint8_t)rounded;
    } else {
        float dt_s = (float)clamped_dt_ms / 1000.0f;
        if (s_ramped_speed_mps < profile_speed) {
            s_ramped_speed_mps = fminf(profile_speed, s_ramped_speed_mps + s_config.acceleration_mps2 * dt_s);
        } else {
            s_ramped_speed_mps = fmaxf(profile_speed, s_ramped_speed_mps - s_config.deceleration_mps2 * dt_s);
        }
        float ff_duty = SpeedController_FeedforwardDuty(s_command.direction, s_ramped_speed_mps);
        float error = s_ramped_speed_mps - fmaxf(0.0f, measured_along);
        float proposed_integral = s_integral_duty + s_config.ki_duty_per_mps_s * error * dt_s;
        float unsaturated = ff_duty + s_config.kp_duty_per_mps * error + proposed_integral;
        float saturated = fminf((float)s_config.max_duty_pct, fmaxf(0.0f, unsaturated));
        /* Conditional integration prevents winding farther into either saturation rail. */
        if ((unsaturated == saturated) || (unsaturated > saturated && error < 0.0f) ||
            (unsaturated < saturated && error > 0.0f)) {
            s_integral_duty = proposed_integral;
        }
        duty = (uint8_t)(saturated + 0.5f);
        if (duty > s_config.max_duty_pct) duty = s_config.max_duty_pct;
    }
    if (duty > s_diag.peak_pwm_pct) s_diag.peak_pwm_pct = duty;
    s_output.duty_pct = duty;
    s_output.cutoff_latched = false;
    s_output.direction = s_command.direction;
    s_output.progress_permille = (uint16_t)fminf(999.0f,
        fmaxf(0.0f, ((float)progress_ticks * 1000.0f) / (float)s_output.target_ticks));
    s_output.measured_speed_mms = (int16_t)(input->measured_speed_mps * 1000.0f);
    return s_output;
}

void DistanceController_Cancel(void)
{
    DistanceController_CancelWithReason(DISTANCE_REASON_CANCELLED);
}

void DistanceController_CancelWithReason(DistanceController_Reason_t reason)
{
    if (s_output.state == DISTANCE_STATE_ACCEPTED || s_output.state == DISTANCE_STATE_RUNNING)
        set_terminal(DISTANCE_STATE_CANCELLED, reason);
}

void DistanceController_Abort(DistanceController_Reason_t reason)
{
    if (s_output.state == DISTANCE_STATE_ACCEPTED || s_output.state == DISTANCE_STATE_RUNNING)
        set_terminal(DISTANCE_STATE_FAULT, reason);
}

bool DistanceController_UpdateSpeed(uint8_t sequence,
                                    DistanceController_ControlMode_t mode,
                                    uint8_t duty_pct,
                                    uint16_t speed_mms,
                                    const DistanceController_Input_t *input,
                                    DistanceController_SpeedReject_t *out_reject_reason)
{
    if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_NONE;
    if (!input) {
        if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_INVALID_PARAM;
        return false;
    }
    if (s_output.state != DISTANCE_STATE_ACCEPTED && s_output.state != DISTANCE_STATE_RUNNING) {
        if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_NOT_ACTIVE;
        return false;
    }
    if (sequence != s_command.sequence) {
        if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_SEQ_MISMATCH;
        return false;
    }
    /* Never restart propulsion once motor cutoff is latched or during final coasting. */
    if (s_cutoff_latched) {
        if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_CUTOFF_LATCHED;
        return false;
    }

    const bool is_pwm = (mode == DISTANCE_CTRL_MODE_PWM);
    const bool is_vel = (mode == DISTANCE_CTRL_MODE_VELOCITY);
    if (!is_pwm && !is_vel) {
        if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_INVALID_PARAM;
        return false;
    }
    if (is_pwm && (duty_pct < 10U || duty_pct > 100U)) {
        if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_INVALID_PARAM;
        return false;
    }
    if (is_vel) {
        if (!s_config.calibration_confirmed && !DistanceController_IsNominalBounded()) {
            if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_NOT_CALIBRATED;
            return false;
        }
        if (speed_mms < s_config.min_speed_mms || speed_mms > s_config.max_speed_mms ||
            (speed_mms % 10U) != 0U ||
            !VelocityEnvelope_Contains(VelocityEnvelope_Limits(s_command.direction), (uint16_t)(speed_mms / 10U))) {
            if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_INVALID_PARAM;
            return false;
        }
    }

    /* Idempotent: identical target is a safe no-op that never disturbs mission state. */
    if (mode == s_command.control_mode &&
        ((is_pwm && duty_pct == s_command.target_duty_pct) ||
         (is_vel && (uint32_t)speed_mms == s_command.speed_mms))) {
        return true;
    }

    /* Compute remaining physical distance from original mission baseline (never reset). */
    const bool ticks_increase = (s_command.direction == 2U);
    uint64_t progress_ticks = 0U;
    if (ticks_increase) {
        if (input->encoder_ticks > s_start_ticks)
            progress_ticks = (uint64_t)input->encoder_ticks - (uint64_t)s_start_ticks;
    } else {
        if (input->encoder_ticks < s_start_ticks)
            progress_ticks = (uint64_t)s_start_ticks - (uint64_t)input->encoder_ticks;
    }
    if (progress_ticks >= (uint64_t)s_output.target_ticks) {
        if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_STOPPING_BOUNDARY;
        return false;
    }
    const float remaining_m = (float)((uint64_t)s_output.target_ticks - progress_ticks) * s_config.meters_per_tick;
    const float measured_along = fmaxf(0.0f, input->measured_speed_mps * (ticks_increase ? 1.0f : -1.0f));
    const float a_coast = (s_config.coast_decel_mps2 > 0.0f) ? s_config.coast_decel_mps2 : DEFAULT_COAST_DECEL_MPS2;

    /* Determine whether this update increases speed; reject speed increases near stopping boundary. */
    const float cur_est_v = (s_command.control_mode == DISTANCE_CTRL_MODE_VELOCITY)
        ? ((float)s_command.speed_mms / 1000.0f)
        : fmaxf(measured_along, 0.009f * (float)s_command.target_duty_pct);
    const float new_est_v = is_vel
        ? ((float)speed_mms / 1000.0f)
        : fmaxf(0.06f, 0.009f * (float)duty_pct);
    const bool increasing = (mode == s_command.control_mode)
        ? (is_pwm ? (duty_pct > s_command.target_duty_pct) : ((uint32_t)speed_mms > s_command.speed_mms))
        : (new_est_v > cur_est_v);
    if (increasing) {
        const float d_req = (new_est_v * new_est_v) / (2.0f * a_coast) +
                            new_est_v * CONTROL_LATENCY_S + MIN_CUTOFF_MARGIN_M;
        if (remaining_m <= d_req) {
            if (out_reject_reason) *out_reject_reason = DISTANCE_SPEED_UPD_STOPPING_BOUNDARY;
            return false;
        }
    }

    /* Bumpless mode transition (PWM -> VELOCITY or VELOCITY -> PWM) preserving exact mission identity. */
    if (mode != s_command.control_mode) {
        if (is_vel) {
            s_ramped_speed_mps = measured_along;
            const float ff = SpeedController_FeedforwardDuty(s_command.direction, s_ramped_speed_mps);
            float integ = (float)s_output.duty_pct - ff;
            if (integ > (float)s_config.max_duty_pct) integ = (float)s_config.max_duty_pct;
            if (integ < -(float)s_config.max_duty_pct) integ = -(float)s_config.max_duty_pct;
            s_integral_duty = integ;
        } else {
            s_ramped_speed_mps = 0.0f;
            s_integral_duty = 0.0f;
        }
        s_command.control_mode = mode;
    }

    if (is_pwm) {
        s_command.target_duty_pct = duty_pct;
        s_command.speed_mms = 0U;
        s_diag.cfg_pwm_pct = duty_pct;
    } else {
        s_command.speed_mms = (uint32_t)speed_mms;
        s_command.target_duty_pct = 0U;
        s_diag.cfg_pwm_pct = 0U;
    }

    /* Update dynamic runtime budget without resetting s_accept_tick, strictly capped by max_runtime_ms. */
    const uint32_t elapsed_ms = elapsed(input->now_ms, s_accept_tick);
    float rem_budget_f = 0.0f;
    if (is_vel) {
        const float v_mps = (float)speed_mms / 1000.0f;
        const float nominal_ms = (remaining_m / v_mps) * 1000.0f;
        const float ramp_ms = ((v_mps / s_config.acceleration_mps2) + (v_mps / s_config.deceleration_mps2)) * 1000.0f;
        rem_budget_f = nominal_ms * 1.25f + ramp_ms + 4000.0f;
    } else {
        const float est_v = fmaxf(0.06f, 0.006f * (float)duty_pct);
        const float nominal_ms = (remaining_m / est_v) * 1000.0f;
        rem_budget_f = fmaxf(5000.0f, nominal_ms * 1.35f + 5000.0f);
    }
    if (isfinite(rem_budget_f) && rem_budget_f > 0.0f) {
        float total_f = (float)elapsed_ms + rem_budget_f;
        if (total_f > (float)s_config.max_runtime_ms) total_f = (float)s_config.max_runtime_ms;
        uint32_t proposed = (uint32_t)(total_f + 0.5f);
        if (proposed > s_mission_max_runtime_ms) {
            s_mission_max_runtime_ms = proposed;
        }
    }
    return true;
}

DistanceController_Command_t DistanceController_GetActiveCommand(void) { return s_command; }
uint32_t DistanceController_GetMissionMaxRuntimeMs(void) { return s_mission_max_runtime_ms; }

DistanceController_Output_t DistanceController_GetOutput(void) { return s_output; }
DistanceController_Diag_t DistanceController_GetDiag(void) { return s_diag; }
