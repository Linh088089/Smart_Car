#include "speed_controller.h"
#include "../../../shared/velocity_envelope.h"

#include <math.h>
#include <string.h>

#define CONTROL_PERIOD_MS 20U
#define MAX_DT_MS 100U
#define STALL_SPEED_MPS 0.03f
#define SETPOINT_DONE_MPS 0.01f
#define MAX_PI_DUTY_PCT VELOCITY_DUTY_CEILING_PCT
#if defined(SPEED_CTRL_ENGINEERING) && defined(SPEED_CTRL_HW_COMMISSIONING)
#error "Engineering normal path and legacy commissioning cannot be built together"
#endif
#if (defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING) || defined(SPEED_CTRL_NOMINAL_BOUNDED)) && defined(SPEED_CTRL_CALIBRATION_CONFIRMED) && SPEED_CTRL_CALIBRATION_CONFIRMED
#error "Commissioning/nominal modes and calibrated production velocity are mutually exclusive"
#endif
#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
static bool s_hw_bench;
static uint32_t s_hw_started;
#endif
#if defined(SPEED_CTRL_HOST_COMMISSIONING) && !defined(__arm__) && !defined(__thumb__)
#define HOST_COMMISSIONING_MS 8000U
static bool s_host_bench;
static uint32_t s_host_started;
#endif

static SpeedController_Config_t s_cfg;
static SpeedController_Output_t s_out;
static uint32_t s_last_tick;
static uint32_t s_stall_since;      /* 0 = not currently stalled */
static bool s_have_target;
static uint8_t s_active_dir;        /* 0 = generic, 1 = CAN_FWD (LUI), 2 = CAN_REV (TIEN) */

typedef struct {
    float speed_mps;
    float duty_pct;
} PwmLutPoint_t;

/* Actual V6 experimental elevated-wheel PWM-velocity measurements (60 sessions, 5,324 steady-state samples,
 * release/evidence_groupD_v6_pwm_characterization/pwm_velocity_summary.csv, 1320 CPR, 16/20 pulley, 65 mm wheel).
 * Strictly monotonic piecewise-linear feedforward; affects closed-loop PI ONLY (never Manual PWM). */
static const PwmLutPoint_t s_lut_tien[] = {
    { 0.0689426523f, 10.0f },
    { 0.1660938628f, 20.0f },
    { 0.2605848375f, 30.0f },
    { 0.3548571429f, 40.0f },
    { 0.4530425532f, 50.0f },
    { 0.5458781362f, 60.0f },
    { 0.6456441281f, 70.0f },
    { 0.7359283154f, 80.0f },
    { 0.8207356322f, 90.0f },
    { 0.9111875000f, 100.0f }
};

/* Actual V6 reverse measurements (10% and 20% PWM measured 0.0000 m/s NO_ROTATION dead-zone).
 * Below 0.24789723 m/s (30% PWM), direction_ff returns 0.0f so PI integrates smoothly without invented low-speed knots. */
static const PwmLutPoint_t s_lut_lui[] = {
    { 0.2478972332f, 30.0f },
    { 0.4135752896f, 40.0f },
    { 0.5439541985f, 50.0f },
    { 0.6320846154f, 60.0f },
    { 0.7078949416f, 70.0f },
    { 0.7490233463f, 80.0f },
    { 0.7596459144f, 90.0f },
    { 0.8845000000f, 100.0f }
};

static const PwmLutPoint_t *direction_table(uint8_t dir, size_t *count)
{
    if (dir == 2U) { *count = sizeof(s_lut_tien) / sizeof(*s_lut_tien); return s_lut_tien; }
    if (dir == 1U) { *count = sizeof(s_lut_lui) / sizeof(*s_lut_lui); return s_lut_lui; }
    *count = 0U;
    return NULL;
}

static float direction_ff(uint8_t dir, float speed)
{
    if (speed <= 0.0f) return 0.0f;
    if (dir == 0U) return s_cfg.ff_offset_duty + s_cfg.ff_duty_per_mps * speed;
    size_t n;
    const PwmLutPoint_t *lut = direction_table(dir, &n);
    if (n < 2U || speed < lut[0].speed_mps) return 0.0f; /* PI-only while ramping below the first measured knot */
    for (size_t i = 1U; i < n; ++i) {
        if (speed <= lut[i].speed_mps) {
            const float t = (speed - lut[i - 1U].speed_mps) / (lut[i].speed_mps - lut[i - 1U].speed_mps);
            return lut[i - 1U].duty_pct + t * (lut[i].duty_pct - lut[i - 1U].duty_pct);
        }
    }
    return lut[n - 1U].duty_pct; /* transient while ramping down from above the table, never extrapolate */
}

static bool target_reachable_for_dir(uint8_t dir, float target)
{
    if (dir == 0U) return true; /* legacy generic controller fixture; CAN never uses it for movement */
    if (dir != 1U && dir != 2U) return false;
    if (target == 0.0f) return true;
#if defined(SPEED_CTRL_NOMINAL_BOUNDED) && (SPEED_CTRL_NOMINAL_BOUNDED != 0)
    const uint16_t cmps = (uint16_t)lroundf(target * 100.0f);
    return VelocityEnvelope_Contains(VelocityEnvelope_Limits(dir), cmps);
#else
    size_t n;
    const PwmLutPoint_t *lut = direction_table(dir, &n);
    return n >= 2U && target >= lut[0].speed_mps && target <= lut[n - 1U].speed_mps;
#endif
}

SpeedController_Config_t SpeedController_DefaultConfig(void)
{
    SpeedController_Config_t c = {
        /* Conservative gains consistent with theoretical 1320 CPR m/s units. */
        .kp_duty_per_mps = 50.0f,
        .ki_duty_per_mps_s = 40.0f,
        .ff_duty_per_mps = 0.0f,
        .ff_offset_duty = 0.0f,
        .accel_mps2 = 0.35f,
        .decel_mps2 = 0.45f,
        .min_target_mps = 0.07f,
        .max_target_mps = 0.90f,
        .sanity_limit_mps = 1.50f,
        .min_duty_pct = 0U,
        .max_duty_pct = VELOCITY_DUTY_CEILING_PCT,
        .stall_ms = 1500U,
        .stall_min_duty_pct = 15U,
#if defined(SPEED_CTRL_CALIBRATION_CONFIRMED) && (SPEED_CTRL_CALIBRATION_CONFIRMED != 0)
        .calibration_confirmed = true
#else
        .calibration_confirmed = false
#endif
    };
    return c;
}

static bool config_valid(const SpeedController_Config_t *c)
{
    return isfinite(c->kp_duty_per_mps) && c->kp_duty_per_mps >= 0.0f &&
           isfinite(c->ki_duty_per_mps_s) && c->ki_duty_per_mps_s >= 0.0f &&
           isfinite(c->ff_duty_per_mps) && c->ff_duty_per_mps >= 0.0f &&
           isfinite(c->ff_offset_duty) && c->ff_offset_duty >= 0.0f &&
           isfinite(c->accel_mps2) && c->accel_mps2 > 0.0f &&
           isfinite(c->decel_mps2) && c->decel_mps2 > 0.0f &&
           isfinite(c->min_target_mps) && c->min_target_mps > 0.0f &&
           isfinite(c->max_target_mps) && c->max_target_mps >= c->min_target_mps &&
           isfinite(c->sanity_limit_mps) && c->sanity_limit_mps > c->max_target_mps &&
           c->max_duty_pct > 0U && c->max_duty_pct <= MAX_PI_DUTY_PCT &&
           c->min_duty_pct <= c->max_duty_pct && c->stall_ms > 0U;
}

static void clear_run_state(void)
{
    s_out.duty_pct = 0U;
    s_out.target_mps = 0.0f;
    s_out.setpoint_mps = 0.0f;
    s_out.integral_duty = 0.0f;
    s_stall_since = 0U;
    s_have_target = false;
    s_active_dir = 0U;
}

void SpeedController_Init(const SpeedController_Config_t *config)
{
    memset(&s_out, 0, sizeof(s_out));
    s_cfg = config ? *config : SpeedController_DefaultConfig();
#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
    s_hw_bench = false;
#endif
#ifdef HOST_COMMISSIONING_MS
    s_host_bench = false;
#endif
    s_out.state = SPEED_STATE_IDLE;
    s_out.reason = SPEED_REASON_NONE;
    s_last_tick = 0U;
    clear_run_state();
}

void SpeedController_Reset(void)
{
#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
    s_hw_bench = false;
#endif
    clear_run_state();
    s_out.state = SPEED_STATE_IDLE;
    s_out.reason = SPEED_REASON_NONE;
    s_out.measured_mps = 0.0f;
}

static void inhibit(SpeedController_Reason_t reason)
{
    clear_run_state();
    s_out.state = SPEED_STATE_INHIBITED;      /* latched until SpeedController_Reset(): never silently resumes or falls back to PWM */
    s_out.reason = reason;
}

#ifdef HOST_COMMISSIONING_MS
void SpeedController_StartHostCommissioning(uint32_t now_ms)
{
    SpeedController_Init(NULL);
    s_host_started = now_ms;
    s_host_bench = true;
}

static bool host_window_valid(uint32_t now_ms)
{
    if (!s_host_bench) return false;
    if (now_ms - s_host_started < HOST_COMMISSIONING_MS) return true;
    s_host_bench = false;
    return false;
}
#endif

#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
void SpeedController_StartHardwareCommissioning(uint32_t now_ms)
{
    SpeedController_Reset();
    s_hw_started = now_ms;
    s_hw_bench = true;
}
#endif

void SpeedController_RejectTarget(void)
{
    inhibit((SpeedController_IsEnabled() || SpeedController_IsNominalBounded()) ? SPEED_REASON_TARGET_INVALID : SPEED_REASON_NOT_CALIBRATED);
}

bool SpeedController_SetTarget(float target_mps, const SpeedController_Input_t *input)
{
    if (!input) return false;
    if (s_out.state == SPEED_STATE_INHIBITED) return false;          /* latched */
    if (!config_valid(&s_cfg)) { inhibit(SPEED_REASON_TARGET_INVALID); return false; }
    bool allowed = s_cfg.calibration_confirmed;
#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
    const bool bench = s_hw_bench && input->now_ms - s_hw_started < VELOCITY_ENGINEERING_MS;
#ifdef SPEED_CTRL_ENGINEERING
    if (bench && (input->direction != 2U || target_mps < VELOCITY_ENGINEERING_MIN_CMPS / 100.0f ||
        target_mps > VELOCITY_ENGINEERING_MAX_CMPS / 100.0f)) return false;
#elif defined(SPEED_CTRL_APP_COMMISSIONING)
    if (bench && (input->direction != 2U || target_mps < 0.30f || target_mps > 0.75f)) return false;
#else
    if (bench && (input->direction != 2U ||
        (target_mps != 0.30f && target_mps != 0.50f && target_mps != 0.75f))) return false;
#endif
    allowed = allowed || bench;
#endif
#ifdef HOST_COMMISSIONING_MS
    const bool host_bench = host_window_valid(input->now_ms);
    allowed = allowed || host_bench;
    if (host_bench && (input->direction != 2U || target_mps > 0.75f)) return false;
#endif
#if defined(SPEED_CTRL_NOMINAL_BOUNDED) && (SPEED_CTRL_NOMINAL_BOUNDED != 0)
    const uint16_t target_cmps = (uint16_t)lroundf(target_mps * 100.0f);
    const bool nominal_ok = SpeedController_IsNominalBounded() &&
        (target_mps == 0.0f || VelocityEnvelope_Contains(VelocityEnvelope_Limits(input->direction), target_cmps));
    allowed = allowed || nominal_ok;
#endif
    if (!allowed) { inhibit(SPEED_REASON_NOT_CALIBRATED); return false; }
    if (!isfinite(target_mps) || target_mps < 0.0f ||
        (target_mps > 0.0f && (target_mps < s_cfg.min_target_mps || target_mps > s_cfg.max_target_mps)) ||
        !target_reachable_for_dir(input->direction, target_mps) ||
        (s_have_target && input->direction != s_active_dir)) {
        /* A bad or unreachable request (e.g. reverse dead-zone) must not change a running regulation. */
        return false;
    }
    if (!input->encoder_valid || !isfinite(input->measured_speed_mps) ||
        fabsf(input->measured_speed_mps) > s_cfg.sanity_limit_mps) {
        inhibit(!input->encoder_valid ? SPEED_REASON_ENCODER_INVALID : SPEED_REASON_SPEED_INVALID);
        return false;
    }
    if (!s_have_target) {
        /* Bumpless start: begin from what the wheel does now and from the duty already applied. */
        s_out.setpoint_mps = fabsf(input->measured_speed_mps);
        s_out.integral_duty = (float)input->current_duty_pct - direction_ff(input->direction, s_out.setpoint_mps);
        if (s_out.integral_duty > (float)s_cfg.max_duty_pct) s_out.integral_duty = (float)s_cfg.max_duty_pct;
        s_last_tick = input->now_ms;
        s_stall_since = 0U;
        s_have_target = true;
    }
    s_active_dir = input->direction;
    s_out.target_mps = target_mps;
    s_out.state = SPEED_STATE_RUNNING;
    s_out.reason = SPEED_REASON_NONE;
    return true;
}

SpeedController_Output_t SpeedController_Process(const SpeedController_Input_t *input)
{
    if (!input || s_out.state != SPEED_STATE_RUNNING) return s_out;

#ifdef HOST_COMMISSIONING_MS
    if (!s_cfg.calibration_confirmed && !host_window_valid(input->now_ms)) {
        inhibit(SPEED_REASON_NOT_CALIBRATED);
        return s_out;
    }
#endif
#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
    if (s_hw_bench && input->now_ms - s_hw_started >= VELOCITY_ENGINEERING_MS) {
        s_hw_bench = false;
        inhibit(SPEED_REASON_NOT_CALIBRATED);
        return s_out;
    }
#endif
    uint32_t dt_ms = input->now_ms - s_last_tick;
    if (dt_ms < CONTROL_PERIOD_MS) return s_out;
    if (dt_ms > MAX_DT_MS) { inhibit(SPEED_REASON_TIMING); return s_out; }
    s_last_tick = input->now_ms;
    const float dt = (float)dt_ms / 1000.0f;

    if (!input->encoder_valid) { inhibit(SPEED_REASON_ENCODER_INVALID); return s_out; }
    if (!isfinite(input->measured_speed_mps) || fabsf(input->measured_speed_mps) > s_cfg.sanity_limit_mps) {
        inhibit(SPEED_REASON_SPEED_INVALID); return s_out;
    }
    const float meas = fabsf(input->measured_speed_mps);
    s_out.measured_mps = meas;

    /* Smooth setpoint: rate-limited toward the target. */
    if (s_out.setpoint_mps < s_out.target_mps) {
        s_out.setpoint_mps += s_cfg.accel_mps2 * dt;
        if (s_out.setpoint_mps > s_out.target_mps) s_out.setpoint_mps = s_out.target_mps;
    } else if (s_out.setpoint_mps > s_out.target_mps) {
        s_out.setpoint_mps -= s_cfg.decel_mps2 * dt;
        if (s_out.setpoint_mps < s_out.target_mps) s_out.setpoint_mps = s_out.target_mps;
    }

    if (s_out.target_mps <= 0.0f && s_out.setpoint_mps <= SETPOINT_DONE_MPS) {
        /* Ramp to zero finished: no output, controller idle (the caller keeps/ends the motion via the drive command). */
        clear_run_state();
        s_out.state = SPEED_STATE_IDLE;
        return s_out;
    }

    const float err = s_out.setpoint_mps - meas;
    const float ff = direction_ff(s_active_dir, s_out.setpoint_mps);
    const float unsat = ff + s_cfg.kp_duty_per_mps * err + s_out.integral_duty;
    const float max_d = (float)s_cfg.max_duty_pct;
    float u = unsat;
    if (u > max_d) u = max_d;
    if (u < 0.0f) u = 0.0f;
    /* Conditional integration (anti-windup): do not integrate further into a saturated output. */
    const bool windup = (unsat > max_d && err > 0.0f) || (unsat < 0.0f && err < 0.0f);
    if (!windup) {
        s_out.integral_duty += s_cfg.ki_duty_per_mps_s * err * dt;
        if (s_out.integral_duty > max_d) s_out.integral_duty = max_d;
        const float min_i = s_active_dir == 0U ? 0.0f : -max_d;
        if (s_out.integral_duty < min_i) s_out.integral_duty = min_i;
    }
    if (u > 0.0f && s_out.setpoint_mps > 0.0f && u < (float)s_cfg.min_duty_pct) u = (float)s_cfg.min_duty_pct;
    s_out.duty_pct = (uint8_t)(u + 0.5f);

    /* Stall: meaningful duty applied but the wheel is not turning. */
    if (s_out.duty_pct >= s_cfg.stall_min_duty_pct && meas < STALL_SPEED_MPS) {
        if (s_stall_since == 0U) s_stall_since = input->now_ms ? input->now_ms : 1U;
        else if (input->now_ms - s_stall_since >= s_cfg.stall_ms) { inhibit(SPEED_REASON_ENCODER_STALL); return s_out; }
    } else {
        s_stall_since = 0U;
    }
    return s_out;
}

SpeedController_Output_t SpeedController_GetOutput(void)
{
    return s_out;
}

bool SpeedController_IsEnabled(void)
{
    return config_valid(&s_cfg) && s_cfg.calibration_confirmed;
}

bool SpeedController_IsNominalBounded(void)
{
#if defined(SPEED_CTRL_NOMINAL_BOUNDED) && (SPEED_CTRL_NOMINAL_BOUNDED != 0)
    return config_valid(&s_cfg) && !s_cfg.calibration_confirmed;
#else
    return false;
#endif
}

float SpeedController_FeedforwardDuty(uint8_t can_dir, float speed_mps)
{
    if (can_dir != 1U && can_dir != 2U) return 0.0f;
    return direction_ff(can_dir, speed_mps);
}
