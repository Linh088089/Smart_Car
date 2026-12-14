/**
  ******************************************************************************
  * @file    vehicle.c
  * @brief   Vehicle State Machine & Coordination Coordinator Implementation
  *          Smart Car System - Project DOAN2 (Task 05)
  ******************************************************************************
  */

#include "vehicle.h"
#include "safety.h"
#include "motor.h"
#include "servo.h"
#include "encoder.h"
#include "can_protocol.h"
#include "distance_controller.h"
#include "speed_controller.h"
#include "../../../shared/velocity_envelope.h"
#include <math.h>
#include <stdio.h>

/* Private state variable */
static volatile Vehicle_State_t s_vehicle_state = VEHICLE_STATE_INIT;
static const char* s_last_transition_reason = "BOOT";
static bool s_session_dist_active;
static bool s_session_had_motor_drive;
static bool s_session_stop_captured;
static int64_t s_session_dist_base_ticks;
static int64_t s_session_stop_ticks;
static int32_t s_session_stop_mm;
static int32_t s_session_cutoff_vel_mms;
static int32_t s_session_dist_mm;
static uint8_t s_session_peak_pwm_pct;
static bool s_session_was_distance_task;
static Vehicle_DistSessionLog_t s_dist_session_log;
static bool s_dist_session_log_pending;
static Vehicle_DistFaultLog_t s_dist_fault_log;
static bool s_dist_fault_log_pending;
static Vehicle_DistSpeedLog_t s_dist_speed_log;
static bool s_dist_speed_log_pending;
static Vehicle_ArmEvent_t s_arm_events[VEHICLE_ARM_EVENT_CAP];
static uint32_t s_arm_event_total;
static uint32_t s_arm_event_read_idx;
static bool s_arm_first_cause_latched;
static uint8_t s_arm_prev_state;
static bool s_arm_prev_armed;
static uint8_t s_distance_sequence;
static uint8_t s_distance_drive_sequence_baseline;
static bool s_distance_drive_sequence_valid;
static uint8_t s_distance_last_status_state = 0xFFU;
static uint8_t s_distance_last_status_reason = 0xFFU;
static uint32_t s_distance_last_status_tick;
static uint8_t s_distance_last_speed_req_id;
static uint8_t s_distance_last_speed_result;
static uint8_t s_distance_last_speed_reject_reason;
static uint8_t s_vel_dir;             /* direction the velocity regulation was started for (0 = none) */
static uint8_t s_vel_applied_duty;
static uint32_t s_vel_duty_tick;
static uint16_t s_vel_target_cmps;     /* last target handed to the regulator */

#ifdef SPEED_CTRL_ENGINEERING
static bool s_eng_running;
static uint32_t s_eng_started, s_eng_stop_count;
#endif

static void velocity_reset(void)
{
    SpeedController_Reset();
#ifdef SPEED_CTRL_ENGINEERING
    s_eng_running = false;
#endif
    s_vel_dir = 0U;
    s_vel_target_cmps = 0U;
    s_vel_applied_duty = 0U;
    s_vel_duty_tick = 0U;
}

#ifdef SPEED_CTRL_HW_COMMISSIONING
#include "pi_bench_policy.h"
static uint8_t pb_phase, pb_target, pb_seq, pb_duty;
static uint32_t pb_grant, pb_start, pb_ramp_at, pb_stop_count;
static const char *pb_reason = "IDLE";

static bool pi_bench_healthy(void)
{
    return Vehicle_IsArmed() && !Safety_IsEStopActive() &&
        CAN_Protocol_GetLinkState() == CAN_LINK_CONNECTED &&
        (CAN_Protocol_GetPublishedFaultFlags() & (uint8_t)~CAN_FAULT_FLAG_CMD_TIMEOUT) == 0U &&
        (CAN_Protocol_GetFaultFlags() & (uint8_t)~CAN_FAULT_FLAG_CMD_TIMEOUT) == 0U &&
        Encoder_IsFeedbackValid() && !SpeedController_IsEnabled();
}

static void pi_bench_end(const char *reason)
{
    pb_phase = 3U;
    pb_reason = reason;
    Vehicle_Disarm(); /* consume the grant; later carrier frames cannot become PWM */
}

#ifdef SPEED_CTRL_APP_COMMISSIONING
/* Match the normal DRIVE_STOP path. Do not reset CAN or Safety sequencing:
 * an old bench refresh can never authorize a new run, and no frame is replayed. */
static void pi_bench_stop_keep_arm(const char *reason)
{
    pb_phase = 3U;
    pb_reason = reason;
    velocity_reset();
    Motor_Stop();
    s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
    s_last_transition_reason = "PI_BENCH_STOP_KEEP_ARM";
}
#endif

bool Vehicle_PiBenchGrant(uint8_t target_cmps, uint32_t now)
{
    if (pb_phase == 1U || pb_phase == 2U) return false;
    CAN_DriveCommand_t last = {0};
    if (!PiBenchTargetValid(target_cmps) || !pi_bench_healthy() ||
        (s_vehicle_state != VEHICLE_STATE_READY && s_vehicle_state != VEHICLE_STATE_MANUAL_STOP) ||
        Motor_GetCurrentDuty() != 0U || !Encoder_IsStationary() ||
        (CAN_Protocol_IsCommandFresh() && CAN_Protocol_GetLatestCommand(&last) == CAN_STATUS_OK && last.direction != 0U) ||
        DistanceController_GetOutput().state == DISTANCE_STATE_RUNNING ||
        DistanceController_GetOutput().state == DISTANCE_STATE_ACCEPTED) return false;
    pb_stop_count = CAN_Protocol_GetAcceptedStopCount();
    pb_target = target_cmps;
    pb_grant = now;
    pb_start = 0U;
    pb_phase = 1U;
    pb_reason = "PENDING";
    return true;
}

void Vehicle_PiBenchCancel(void)
{
    if (pb_phase == 1U || pb_phase == 2U) pi_bench_end("LOCAL_STOP");
}

uint8_t Vehicle_PiBenchStatus(uint8_t *target_cmps, uint32_t *started, const char **reason)
{
    *target_cmps = pb_target; *started = pb_start; *reason = pb_reason;
    return pb_phase;
}

static bool pi_bench_step(uint32_t now)
{
#ifndef SPEED_CTRL_APP_COMMISSIONING
    if (pb_phase != 1U && pb_phase != 2U) return false;
#endif
    CAN_DriveCommand_t cmd = {0};
    const uint32_t primask = __get_PRIMASK(); __disable_irq();
    const bool fresh = CAN_Protocol_IsCommandFresh() && !Safety_IsCommandTimedOut() &&
        CAN_Protocol_GetLatestCommand(&cmd) == CAN_STATUS_OK;
    const uint32_t stop_count = CAN_Protocol_GetAcceptedStopCount();
    __set_PRIMASK(primask);
#ifdef SPEED_CTRL_APP_COMMISSIONING
    const bool carrier = cmd.direction == 2U && cmd.speed_mode == CAN_DRIVE_MODE_APP_BENCH &&
        cmd.speed_duty == 30U && cmd.target_cmps >= 30U && cmd.target_cmps <= 75U;
    if (pb_phase != 2U) {
        if (!fresh || cmd.speed_mode != CAN_DRIVE_MODE_APP_BENCH) return false;
        if (!Vehicle_IsArmed()) return true; /* only regular ARM can authorize motion */
        if (!cmd.bench_begin) {
            /* Old refresh is not a grant. Do not leave an unrelated PWM output running behind it. */
            if (Motor_GetCurrentDuty() != 0U || (s_vehicle_state != VEHICLE_STATE_READY &&
                s_vehicle_state != VEHICLE_STATE_MANUAL_STOP)) pi_bench_end("UNEXPECTED_BENCH_REFRESH");
            return true;
        }
        if (!carrier || !pi_bench_healthy() || !Encoder_IsStationary() || Motor_GetCurrentDuty() != 0U ||
            (s_vehicle_state != VEHICLE_STATE_READY && s_vehicle_state != VEHICLE_STATE_MANUAL_STOP) ||
            DistanceController_GetOutput().state == DISTANCE_STATE_RUNNING ||
            DistanceController_GetOutput().state == DISTANCE_STATE_ACCEPTED) {
            pi_bench_end("APP_START_INTERLOCK"); return true;
        }
        pb_target = cmd.target_cmps;
        pb_grant = cmd.rx_timestamp_ms - 1U;
        pb_stop_count = stop_count;
        pb_phase = 1U;
    }
#else
    const bool carrier = cmd.direction == 2U && cmd.speed_mode == CAN_DRIVE_MODE_PWM &&
        cmd.speed_duty == PI_BENCH_CARRIER_DUTY;
#endif
    const bool running = pb_phase == 2U;
    const bool healthy = pi_bench_healthy();
#ifdef SPEED_CTRL_APP_COMMISSIONING
    if (running) {
        switch (PiBenchAppEnd(healthy, fresh, stop_count != pb_stop_count, carrier,
            now - pb_start, cmd.bench_begin && cmd.sequence_num != pb_seq)) {
            case PI_END_STOP: pi_bench_stop_keep_arm("STOP"); return true;
            case PI_END_TIMEOUT: pi_bench_stop_keep_arm("TIMEOUT"); return true;
            case PI_END_INTERLOCK: pi_bench_end("INTERLOCK"); return true;
            case PI_END_LEASE_LOST: pi_bench_end("LEASE_LOST"); return true;
            case PI_END_UNEXPECTED_BEGIN: pi_bench_end("UNEXPECTED_BENCH_BEGIN"); return true;
            case PI_END_NONE: break;
        }
    }
#else
    if (stop_count != pb_stop_count) { pi_bench_end("STOP"); return true; }
#endif
    const PiBenchAction action = PiBenchDecide(now, pb_grant, pb_start, running, healthy,
        fresh, cmd.direction == 0U, carrier, cmd.rx_timestamp_ms);
    if (action == PI_BENCH_WAIT) return true;
    if (action == PI_BENCH_ABORT) {
        const bool timeout = now - (running ? pb_start : pb_grant) >= (running ? PI_BENCH_RUN_MS : PI_BENCH_GRANT_MS);
        pi_bench_end(!healthy ? "INTERLOCK" : timeout ? "TIMEOUT" :
            !fresh ? "LEASE_LOST" : cmd.direction == 0U ? "STOP" : "WRONG_OR_STALE_CARRIER");
        return true;
    }
    if (action == PI_BENCH_START || cmd.sequence_num != pb_seq) {
        if (!Safety_ValidateSequenceNumber(cmd.sequence_num)) { pi_bench_end("SEQUENCE"); return true; }
        pb_seq = cmd.sequence_num;
    }
#ifdef SPEED_CTRL_APP_COMMISSIONING
    const float target = (float)cmd.target_cmps / 100.0f;
#else
    const float target = (float)pb_target / 100.0f;
#endif
    const SpeedController_Input_t in = { .now_ms = now, .measured_speed_mps = Encoder_GetWheelSpeed(),
        .encoder_valid = Encoder_IsFeedbackValid(), .current_duty_pct = Motor_GetCurrentDuty(), .direction = 2U };
    if (!isfinite(in.measured_speed_mps) || in.measured_speed_mps < -0.05f || in.measured_speed_mps > target + 0.20f) {
        pi_bench_end("SPEED_INTERLOCK"); return true;
    }
    if (action == PI_BENCH_START) {
        if (!Encoder_IsStationary() || Motor_GetCurrentDuty() != 0U) { pi_bench_end("NOT_STATIONARY"); return true; }
        SpeedController_StartHardwareCommissioning(now);
        if (!SpeedController_SetTarget(target, &in)) { pi_bench_end("TARGET_REJECTED"); return true; }
        pb_stop_count = stop_count;
        pb_phase = 2U; pb_start = pb_ramp_at = now; pb_duty = 0U; pb_reason = "RUNNING";
        s_vehicle_state = VEHICLE_STATE_MANUAL_REVERSE;
        s_last_transition_reason = "PI_BENCH_FORWARD";
    }
#ifdef SPEED_CTRL_APP_COMMISSIONING
    if (pb_target != cmd.target_cmps) {
        if (!SpeedController_SetTarget(target, &in)) { pi_bench_end("TARGET_REJECTED"); return true; }
        pb_target = cmd.target_cmps;
    }
#endif
    Servo_SetAngle((float)cmd.steer_angle_ddeg / 10.0f);
    const SpeedController_Output_t out = SpeedController_Process(&in);
    if (out.state != SPEED_STATE_RUNNING) {
        pi_bench_end(out.reason == SPEED_REASON_ENCODER_STALL ? "PI_STALL" :
            out.reason == SPEED_REASON_TIMING ? "PI_TIMING" : "PI_INHIBITED"); return true;
    }
    if (now - pb_ramp_at >= 40U) {
        pb_ramp_at = now;
        if (pb_duty < out.duty_pct) ++pb_duty;
        else if (pb_duty > out.duty_pct) pb_duty = pb_duty - out.duty_pct > 4 ? (uint8_t)(pb_duty - 4U) : out.duty_pct;
    }
    const Motor_Status_t status = pb_duty ? Motor_Reverse(pb_duty) : Motor_Stop();
    if (status != MOTOR_STATUS_OK && status != MOTOR_STATUS_BUSY_REVERSING && status != MOTOR_STATUS_STATIONARY_REQUIRED)
        pi_bench_end("MOTOR_ERROR");
    return true;
}
#endif

const char* Vehicle_GetLastTransitionReason(void) { return s_last_transition_reason; }

static bool distance_task_active(void)
{
    DistanceController_State_t state = DistanceController_GetOutput().state;
    return state == DISTANCE_STATE_ACCEPTED || state == DISTANCE_STATE_RUNNING;
}

static DistanceController_Input_t distance_input(uint32_t now)
{
    DistanceController_Input_t input = {0};
    Vehicle_State_t vehicle_state = s_vehicle_state;
    input.now_ms = now;
    input.encoder_ticks = Encoder_GetCount();
    input.measured_speed_mps = Encoder_GetWheelSpeed();
    input.encoder_valid = Encoder_IsFeedbackValid() != 0U;
    input.encoder_stationary = Encoder_IsStationary() != 0U;
    input.can_connected = CAN_Protocol_GetLinkState() == CAN_LINK_CONNECTED;
    /* Keep armed status true during an active task; start_permitted separately
     * prevents taking over motion already in progress. */
    input.vehicle_ready = Vehicle_IsArmed();
    input.start_permitted = vehicle_state == VEHICLE_STATE_READY ||
                            vehicle_state == VEHICLE_STATE_MANUAL_STOP;
    /* Independent steering & distance: require servo enabled, do NOT require angle == 0. */
    input.servo_centered = (Servo_GetState() == SERVO_STATE_ENABLED);
    input.safety_clear = !Safety_IsEStopActive() &&
        (Safety_GetFaultFlags() & (uint8_t)~SAFETY_FAULT_CMD_TIMEOUT) == SAFETY_FAULT_NONE;
    input.motor_healthy = Motor_GetState() != MOTOR_STATE_ERROR;
    CAN_DistanceLease_t lease = {0};
    CAN_Protocol_GetDistanceLease(&lease);
    input.lease_present = lease.is_fresh;
    input.lease_command_sequence = lease.command_sequence;
    input.lease_counter = lease.lease_counter;
    input.lease_rx_tick_ms = lease.rx_timestamp_ms;
    return input;
}

static CAN_DistanceStatusState_t can_distance_state(DistanceController_State_t state)
{
    switch (state) {
        case DISTANCE_STATE_ACCEPTED: return CAN_DISTANCE_STATUS_ACCEPTED;
        case DISTANCE_STATE_RUNNING: return CAN_DISTANCE_STATUS_RUNNING;
        case DISTANCE_STATE_COMPLETED: return CAN_DISTANCE_STATUS_COMPLETED;
        case DISTANCE_STATE_CANCELLED: return CAN_DISTANCE_STATUS_CANCELLED;
        case DISTANCE_STATE_FAULT: return CAN_DISTANCE_STATUS_FAULT;
        default: return CAN_DISTANCE_STATUS_IDLE;
    }
}

static void send_distance_speed_ack(void)
{
    DistanceController_Command_t active = DistanceController_GetActiveCommand();
    DistanceController_Output_t output = DistanceController_GetOutput();
    uint8_t active_mode = (active.control_mode == DISTANCE_CTRL_MODE_PWM)
        ? CAN_LEASE_SPEED_PWM : CAN_LEASE_SPEED_VELOCITY;
    uint16_t active_target = (active.control_mode == DISTANCE_CTRL_MODE_PWM)
        ? (uint16_t)active.target_duty_pct : (uint16_t)active.speed_mms;
    (void)CAN_Protocol_SendDistanceSpeedAck(
        s_distance_sequence,
        s_distance_last_speed_req_id,
        s_distance_last_speed_result,
        output.cutoff_latched,
        s_distance_last_speed_reject_reason,
        active_mode,
        active_target);
}

static void send_distance_status(uint32_t now, bool force)
{
    DistanceController_Output_t output = DistanceController_GetOutput();
    uint8_t state = (uint8_t)output.state;
    uint8_t reason = (uint8_t)output.reason;
    bool changed = state != s_distance_last_status_state || reason != s_distance_last_status_reason;
    bool progress_due = output.state == DISTANCE_STATE_RUNNING && (uint32_t)(now - s_distance_last_status_tick) >= 100U;
    if (!force && !changed && !progress_due) return;
    (void)CAN_Protocol_SendDistanceStatus(s_distance_sequence, can_distance_state(output.state),
        reason, output.progress_permille, output.measured_speed_mms);
    send_distance_speed_ack();
    s_distance_last_status_state = state;
    s_distance_last_status_reason = reason;
    s_distance_last_status_tick = now;
}

static void cancel_distance_task(DistanceController_Reason_t reason, uint32_t now)
{
    if (!distance_task_active()) return;
    DistanceController_CancelWithReason(reason);
    (void)Motor_Stop();
    send_distance_status(now, true);
}

static void reject_distance_command(const CAN_DistanceCommand_t *command,
                                    DistanceController_Reason_t reason)
{
    if (command == NULL || !command->has_sequence) return;
    (void)CAN_Protocol_SendDistanceStatus(command->sequence_num, CAN_DISTANCE_STATUS_REJECTED,
        (uint8_t)reason, 0U, (int16_t)(Encoder_GetWheelSpeed() * 1000.0f));
}

static void apply_distance_task(uint32_t now)
{
    if (!distance_task_active()) return;

    if (CAN_Protocol_GetLinkState() != CAN_LINK_CONNECTED) {
        DistanceController_Abort(DISTANCE_REASON_CAN_DISCONNECTED);
    } else {
        uint8_t critical_faults = Safety_GetFaultFlags() & (uint8_t)~SAFETY_FAULT_CMD_TIMEOUT;
        if (Safety_IsEStopActive()) {
            cancel_distance_task(DISTANCE_REASON_ESTOP, now);
            return;
        }
        if (critical_faults != SAFETY_FAULT_NONE) {
            DistanceController_Abort(DISTANCE_REASON_SAFETY_FAULT);
        }
    }

    if (!distance_task_active()) {
        (void)Motor_Stop();
        s_vehicle_state = VEHICLE_STATE_FAULT;
        s_last_transition_reason = "DISTANCE_TASK_FAULT";
        Servo_Disable();
        send_distance_status(now, true);
        return;
    }

    CAN_DistanceCancel_t cancel = {0};
    if (CAN_Protocol_TakeDistanceCancel(&cancel) && cancel.command_sequence == s_distance_sequence) {
        cancel_distance_task(DISTANCE_REASON_CANCELLED, now);
        s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
        s_last_transition_reason = "DISTANCE_CANCELLED";
        return;
    }

    CAN_DriveCommand_t drive = {0};
    if (CAN_Protocol_GetLatestCommand(&drive) == CAN_STATUS_OK && drive.is_fresh &&
        (!s_distance_drive_sequence_valid || drive.sequence_num != s_distance_drive_sequence_baseline)) {
        /* Any newly arriving manual DRIVE/STOP preempts autonomous motion. The frame
         * is consumed so it cannot replay as a manual movement on the next loop. */
        DistanceController_Reason_t reason = (drive.direction == 0U && drive.speed_duty == 0U)
            ? DISTANCE_REASON_STOP_REQUEST : DISTANCE_REASON_CANCELLED;
        cancel_distance_task(reason, now);
        CAN_Protocol_InvalidateDriveCommand();
        s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
        s_last_transition_reason = "DISTANCE_PREEMPTED_BY_DRIVE";
        return;
    }

    DistanceController_Input_t input = distance_input(now);
    /* Apply live steering and live speed/mode updates from 0x103 lease without restarting mission. */
    CAN_DistanceLease_t steer_lease = {0};
    bool speed_upd_logged = false;
    Vehicle_DistSpeedLog_t speed_upd_snap = {0};
    CAN_Protocol_GetDistanceLease(&steer_lease);
    if (steer_lease.is_fresh && steer_lease.command_sequence == s_distance_sequence) {
        if (steer_lease.has_steer) {
            (void)Servo_SetAngle((float)steer_lease.steer_ddeg / 10.0f);
        }
        if (steer_lease.has_speed_update) {
            /* Correlated request deduplication: each non-zero speed_req_id is evaluated ONCE
             * so repeated lease frames never re-apply a rejected update or alter mission timing. */
            const bool is_new_req = (steer_lease.speed_req_id == 0U) ||
                                    (steer_lease.speed_req_id != s_distance_last_speed_req_id);
            if (is_new_req) {
                DistanceController_Command_t prev_cmd = DistanceController_GetActiveCommand();
                DistanceController_SpeedReject_t rej = DISTANCE_SPEED_UPD_INVALID_PARAM;
                bool ok = false;
                if (steer_lease.speed_mode == CAN_LEASE_SPEED_PWM) {
                    ok = DistanceController_UpdateSpeed(s_distance_sequence, DISTANCE_CTRL_MODE_PWM,
                        (uint8_t)steer_lease.speed_or_duty, 0U, &input, &rej);
                } else if (steer_lease.speed_mode == CAN_LEASE_SPEED_VELOCITY) {
                    ok = DistanceController_UpdateSpeed(s_distance_sequence, DISTANCE_CTRL_MODE_VELOCITY,
                        0U, steer_lease.speed_or_duty, &input, &rej);
                }
                s_distance_last_speed_req_id = steer_lease.speed_req_id;
                s_distance_last_speed_result = ok ? CAN_SPEED_ACK_ACCEPTED : CAN_SPEED_ACK_REJECTED;
                s_distance_last_speed_reject_reason = ok ? (uint8_t)DISTANCE_SPEED_UPD_NONE : (uint8_t)rej;
                send_distance_speed_ack();
                speed_upd_logged = true;
                speed_upd_snap.seq = s_distance_sequence;
                speed_upd_snap.req_id = steer_lease.speed_req_id;
                speed_upd_snap.old_mode = (prev_cmd.control_mode == DISTANCE_CTRL_MODE_PWM) ? 1U : 2U;
                speed_upd_snap.new_mode = steer_lease.speed_mode;
                speed_upd_snap.old_target = (prev_cmd.control_mode == DISTANCE_CTRL_MODE_PWM)
                    ? (uint16_t)prev_cmd.target_duty_pct : (uint16_t)prev_cmd.speed_mms;
                speed_upd_snap.new_target = steer_lease.speed_or_duty;
                speed_upd_snap.ok = ok ? 1U : 0U;
                speed_upd_snap.rej = ok ? 0U : (uint8_t)rej;
            }
        }
    }
    DistanceController_Output_t output = DistanceController_Process(&input);
    if (output.state == DISTANCE_STATE_RUNNING) {
        Motor_Status_t result = output.duty_pct == 0U ? Motor_Stop() : output.direction == 1U
            ? Motor_Forward(output.duty_pct) : Motor_Reverse(output.duty_pct);
        if (result != MOTOR_STATUS_OK && result != MOTOR_STATUS_BUSY_REVERSING) {
            DistanceController_Abort(DISTANCE_REASON_MOTOR_ERROR);
            (void)Motor_Stop();
            s_vehicle_state = VEHICLE_STATE_FAULT;
            s_last_transition_reason = "DISTANCE_MOTOR_ERROR";
            Servo_Disable();
        } else {
            s_vehicle_state = output.duty_pct == 0U ? VEHICLE_STATE_MANUAL_STOP : output.direction == 1U
                ? VEHICLE_STATE_MANUAL_FORWARD : VEHICLE_STATE_MANUAL_REVERSE;
            s_last_transition_reason = "DISTANCE_RUNNING";
        }
        if (speed_upd_logged) {
            speed_upd_snap.applied_duty = Motor_GetCurrentDuty();
            speed_upd_snap.speed_mms = output.measured_speed_mms;
            s_dist_speed_log = speed_upd_snap;
            s_dist_speed_log_pending = true;
        }
    } else if (output.state == DISTANCE_STATE_COMPLETED) {
        (void)Motor_Stop();
        s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
        s_last_transition_reason = "DISTANCE_COMPLETED";
    } else if (output.state == DISTANCE_STATE_FAULT) {
        s_dist_fault_log.reason = (uint8_t)output.reason;
        s_dist_fault_log.duty_pct = output.duty_pct;
        s_dist_fault_log.ticks = (int32_t)Encoder_GetCount();
        s_dist_fault_log.target_ticks = output.target_ticks;
        s_dist_fault_log_pending = true;
        (void)Motor_Stop();
        if (output.reason == DISTANCE_REASON_ENCODER_STALL &&
            CAN_Protocol_GetLinkState() == CAN_LINK_CONNECTED &&
            !Safety_IsEStopActive() &&
            (Safety_GetFaultFlags() & (uint8_t)~SAFETY_FAULT_CMD_TIMEOUT) == SAFETY_FAULT_NONE &&
            Motor_GetState() != MOTOR_STATE_ERROR &&
            Encoder_IsFeedbackValid() != 0U) {
            /* Insufficient starting torque / low-speed stall: stop motor immediately,
             * report DISTANCE_STATE_FAULT + ENCODER_STALL on CAN, and retain ARM
             * (matching SpeedController stall policy) because all critical safety
             * interlocks remain healthy. Operator must issue a new command. */
            s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
            s_last_transition_reason = "DISTANCE_STALL_STOP_KEEP_ARM";
        } else {
            Servo_Disable();
            s_vehicle_state = VEHICLE_STATE_FAULT;
            s_last_transition_reason = "DISTANCE_TASK_FAULT";
        }
    } else if (output.state == DISTANCE_STATE_CANCELLED) {
        (void)Motor_Stop();
        s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
        s_last_transition_reason = "DISTANCE_CANCELLED";
    }
    send_distance_status(now, false);
}

/* ========================================================================== */
/* Public Vehicle Coordination Implementation                                 */
/* ========================================================================== */

Vehicle_Status_t Vehicle_Init(void)
{
    DistanceController_Config_t distance_config = DistanceController_DefaultConfig();
    distance_config.meters_per_tick = Encoder_GetMetersPerTick();
    distance_config.cpr = Encoder_GetCPR();
    distance_config.gear_ratio = ENCODER_DEFAULT_GEAR_RATIO;
    distance_config.wheel_diameter_m = ENCODER_DEFAULT_WHEEL_DIAMETER;
    /* Physical calibration is not yet confirmed: multi-point ground verification required. */
    distance_config.calibration_confirmed = false;
    DistanceController_Init(&distance_config);
    SpeedController_Init(NULL);   /* provisional gains; calibration_confirmed=false => VELOCITY refused (motor stops) until calibrated */
    s_distance_sequence = 0U;
    s_distance_drive_sequence_baseline = 0U;
    s_distance_drive_sequence_valid = false;
    s_session_dist_active = false;
    s_session_had_motor_drive = false;
    s_session_stop_captured = false;
    s_session_dist_base_ticks = 0;
    s_session_stop_ticks = 0;
    s_session_stop_mm = 0;
    s_session_cutoff_vel_mms = 0;
    s_session_dist_mm = 0;
    s_session_peak_pwm_pct = 0U;
    s_session_was_distance_task = false;
    s_dist_session_log_pending = false;
    s_dist_fault_log_pending = false;
    s_dist_speed_log_pending = false;
    s_arm_event_total = 0U;
    s_arm_event_read_idx = 0U;
    s_arm_first_cause_latched = false;
    s_arm_prev_state = (uint8_t)VEHICLE_STATE_INIT;
    s_arm_prev_armed = false;
    s_distance_last_status_state = 0xFFU;
    s_distance_last_status_reason = 0xFFU;
    s_distance_last_status_tick = 0U;
    s_distance_last_speed_req_id = 0U;
    s_distance_last_speed_result = CAN_SPEED_ACK_BASELINE;
    s_distance_last_speed_reject_reason = 0U;
    s_vehicle_state = VEHICLE_STATE_INIT;
    s_last_transition_reason = "BOOT_INIT";

    /* Enforce safe initial condition: Motor in Coast, Servo Disabled */
    Motor_Stop();
    Servo_Disable();

    /* Transition directly to safe quiescent state DISARMED */
    s_vehicle_state = VEHICLE_STATE_DISARMED;
    s_last_transition_reason = "BOOT_SAFE_DISARMED";

    return VEHICLE_STATUS_OK;
}

Vehicle_Status_t Vehicle_Arm(void)
{
    if (distance_task_active()) {
        s_last_transition_reason = "ARM_REJECT_DISTANCE_ACTIVE";
        return VEHICLE_STATUS_ERROR;
    }
    /* Arming Preconditions:
     * 1. E-Stop must NOT be active.
     * 2. Critical safety faults must NOT be present.
     * 3. CAN Link must be healthy and CONNECTED.
     * 4. Vehicle must be stationary.
     */
    if (Safety_IsEStopActive())
    {
        s_last_transition_reason = "ARM_REJECT_ESTOP";
        return VEHICLE_STATUS_ESTOP_ACTIVE;
    }

    if (CAN_Protocol_GetLinkState() != CAN_LINK_CONNECTED)
    {
        s_last_transition_reason = "ARM_REJECT_CAN_LINK";
        return VEHICLE_STATUS_ERROR;
    }

    if (Encoder_IsStationary() == 0U)
    {
        s_last_transition_reason = "ARM_REJECT_NOT_STATIONARY";
        return VEHICLE_STATUS_ERROR;
    }

    uint8_t faults = Safety_GetFaultFlags() & (uint8_t)(~SAFETY_FAULT_CMD_TIMEOUT);
    if (faults != SAFETY_FAULT_NONE)
    {
        s_last_transition_reason = "ARM_REJECT_FAULT";
        return VEHICLE_STATUS_ERROR;
    }

    /* Actions upon Arming:
     * 1. Enable Servo PWM generation.
     * 2. Center steering to 0.0 deg.
     * 3. Ensure motor is in Coast.
     * 4. Reset sequence tracker.
     */
    CAN_Protocol_InvalidateDriveCommand();
    if (Servo_Enable() != SERVO_STATUS_OK) { Motor_Stop(); s_last_transition_reason = "ARM_REJECT_SERVO"; return VEHICLE_STATUS_ERROR; }
    Servo_Center();
    Motor_Stop();
    Safety_ResetSequenceTracker();

    s_vehicle_state = VEHICLE_STATE_READY;
    s_last_transition_reason = "ARM_ACCEPTED";
    return VEHICLE_STATUS_OK;
}

Vehicle_Status_t Vehicle_Disarm(void)
{
#ifdef SPEED_CTRL_HW_COMMISSIONING
    if (pb_phase == 1U || pb_phase == 2U) { pb_phase = 3U; pb_reason = "DISARM"; }
#endif
    velocity_reset();
    cancel_distance_task(DISTANCE_REASON_DISARM_REQUEST, HAL_GetTick());
    CAN_Protocol_InvalidateDriveCommand();
    Safety_ResetSequenceTracker();
    /* Immediately halt motor drive and disable servo PWM */
    Motor_Stop();
    Servo_Disable();

    s_vehicle_state = VEHICLE_STATE_DISARMED;
    s_last_transition_reason = "DISARM_COMMAND";
    return VEHICLE_STATUS_OK;
}

bool Vehicle_IsArmed(void)
{
    return (s_vehicle_state == VEHICLE_STATE_READY ||
            s_vehicle_state == VEHICLE_STATE_MANUAL_FORWARD ||
            s_vehicle_state == VEHICLE_STATE_MANUAL_REVERSE ||
            s_vehicle_state == VEHICLE_STATE_MANUAL_STOP);
}

Vehicle_State_t Vehicle_GetState(void)
{
    return s_vehicle_state;
}

const char* Vehicle_GetStateString(Vehicle_State_t state)
{
    switch (state)
    {
        case VEHICLE_STATE_INIT:           return "INIT";
        case VEHICLE_STATE_DISARMED:       return "DISARMED";
        case VEHICLE_STATE_READY:          return "READY";
        case VEHICLE_STATE_MANUAL_FORWARD: return "MANUAL_FORWARD";
        case VEHICLE_STATE_MANUAL_REVERSE: return "MANUAL_REVERSE";
        case VEHICLE_STATE_MANUAL_STOP:    return "MANUAL_STOP";
        case VEHICLE_STATE_FAULT:          return "FAULT";
        case VEHICLE_STATE_ESTOP:          return "ESTOP";
        default:                           return "UNKNOWN";
    }
}

static void update_session_distance(void)
{
    const uint8_t cur_duty = Motor_GetCurrentDuty();
    const bool task_active = distance_task_active();
    const bool motion_or_task = (cur_duty > 0U) || task_active;
    if (!s_session_dist_active) {
        if (motion_or_task) {
            s_session_dist_base_ticks = Encoder_GetCount();
            s_session_stop_ticks = s_session_dist_base_ticks;
            s_session_had_motor_drive = (cur_duty > 0U);
            s_session_stop_captured = false;
            s_session_stop_mm = 0;
            s_session_cutoff_vel_mms = 0;
            s_session_dist_mm = 0;
            s_session_peak_pwm_pct = cur_duty;
            s_session_was_distance_task = task_active;
            s_session_dist_active = true;
        }
        return;
    }

    if (task_active) s_session_was_distance_task = true;
    if (cur_duty > 0U) {
        s_session_had_motor_drive = true;
        if (cur_duty > s_session_peak_pwm_pct) s_session_peak_pwm_pct = cur_duty;
    }

    int64_t current_ticks = Encoder_GetCount();
    int64_t delta_ticks = current_ticks - s_session_dist_base_ticks;
    s_session_dist_mm = Encoder_TicksToDistanceMm(delta_ticks);

    /* Capture exact motor PWM=0 cutoff point separately from stationary confirmation. */
    if (!s_session_stop_captured && ((s_session_had_motor_drive && cur_duty == 0U) || !motion_or_task)) {
        s_session_stop_ticks = current_ticks;
        s_session_stop_mm = s_session_dist_mm;
        s_session_cutoff_vel_mms = (int32_t)lroundf(Encoder_GetWheelSpeed() * 1000.0f);
        s_session_stop_captured = true;
    }

    if (!motion_or_task && Encoder_IsStationary() != 0U) {
        int64_t coasting_ticks = current_ticks - s_session_stop_ticks;
        int32_t coasting_mm = Encoder_TicksToDistanceMm(coasting_ticks);
        DistanceController_Diag_t ddiag = DistanceController_GetDiag();
        uint32_t target_mm = s_session_was_distance_task ? ddiag.target_mm : 0U;

        s_dist_session_log.start_ticks = (int32_t)s_session_dist_base_ticks;
        s_dist_session_log.stop_ticks = (int32_t)s_session_stop_ticks;
        s_dist_session_log.final_ticks = (int32_t)current_ticks;
        s_dist_session_log.delta_ticks = (int32_t)delta_ticks;
        s_dist_session_log.coasting_ticks = (int32_t)coasting_ticks;
        s_dist_session_log.stop_mm = s_session_stop_mm;
        s_dist_session_log.final_mm = s_session_dist_mm;
        s_dist_session_log.coasting_mm = coasting_mm;
        s_dist_session_log.target_mm = target_mm;
        s_dist_session_log.stopping_err_mm = target_mm > 0U ? (s_session_dist_mm - (int32_t)target_mm) : 0;
        s_dist_session_log.cutoff_vel_mms = (s_session_was_distance_task && ddiag.cutoff_captured)
            ? ddiag.cutoff_vel_mms : s_session_cutoff_vel_mms;
        s_dist_session_log.rem_at_cutoff_mm = (s_session_was_distance_task && ddiag.cutoff_captured)
            ? ddiag.rem_at_cutoff_mm : 0;
        s_dist_session_log.cfg_pwm_pct = s_session_was_distance_task ? ddiag.cfg_pwm_pct : 0U;
        s_dist_session_log.peak_pwm_pct = s_session_peak_pwm_pct;
        s_dist_session_log.mpt_nm = (uint32_t)llround((double)Encoder_GetMetersPerTick() * 1000000000.0);
        s_dist_session_log.reason = s_last_transition_reason ? s_last_transition_reason : "STOP";
        s_dist_session_log_pending = true;
        s_session_dist_active = false;
        s_session_had_motor_drive = false;
        s_session_stop_captured = false;
        s_session_was_distance_task = false;
        s_session_peak_pwm_pct = 0U;
        s_session_dist_mm = 0;
    }
}

bool Vehicle_TakeDistSessionLog(Vehicle_DistSessionLog_t *out)
{
    if (!out || !s_dist_session_log_pending) return false;
    *out = s_dist_session_log;
    s_dist_session_log_pending = false;
    return true;
}

bool Vehicle_TakeDistFaultLog(Vehicle_DistFaultLog_t *out)
{
    if (!out || !s_dist_fault_log_pending) return false;
    *out = s_dist_fault_log;
    s_dist_fault_log_pending = false;
    return true;
}

bool Vehicle_TakeDistSpeedLog(Vehicle_DistSpeedLog_t *out)
{
    if (!out || !s_dist_speed_log_pending) return false;
    *out = s_dist_speed_log;
    s_dist_speed_log_pending = false;
    return true;
}

static void record_arm_event_if_changed(uint32_t now_ms)
{
    uint8_t cur_state = (uint8_t)s_vehicle_state;
    bool cur_armed = Vehicle_IsArmed();
    bool fault_entry = (cur_state == (uint8_t)VEHICLE_STATE_FAULT || cur_state == (uint8_t)VEHICLE_STATE_ESTOP) &&
                       (cur_state != s_arm_prev_state);
    if (cur_armed != s_arm_prev_armed || fault_entry) {
        uint8_t is_first = 0U;
        if (cur_armed && !s_arm_prev_armed) {
            s_arm_first_cause_latched = false;
            is_first = 1U;
        } else if (!s_arm_first_cause_latched) {
            s_arm_first_cause_latched = true;
            is_first = 1U;
        }
        Vehicle_ArmEvent_t ev;
        ev.timestamp_ms = now_ms;
        ev.seq = ++s_arm_event_total;
        ev.prev_state = s_arm_prev_state;
        ev.new_state = cur_state;
        ev.prev_armed = s_arm_prev_armed ? 1U : 0U;
        ev.new_armed = cur_armed ? 1U : 0U;
        ev.is_first_cause = is_first;
        ev.fault_flags = Safety_GetFaultFlags();
        ev.dist_reason = (uint8_t)DistanceController_GetOutput().reason;
        ev.dist_seq = s_distance_sequence;
        ev.duty_pct = Motor_GetCurrentDuty();
        ev.dist_mm = s_session_dist_mm;
        ev.reason = s_last_transition_reason ? s_last_transition_reason : "NONE";
        s_arm_events[(ev.seq - 1U) % VEHICLE_ARM_EVENT_CAP] = ev;
    }
    s_arm_prev_state = cur_state;
    s_arm_prev_armed = cur_armed;
}

bool Vehicle_TakeArmEventLog(Vehicle_ArmEvent_t *out)
{
    if (!out || s_arm_event_read_idx >= s_arm_event_total) return false;
    if (s_arm_event_total > VEHICLE_ARM_EVENT_CAP &&
        s_arm_event_read_idx < s_arm_event_total - VEHICLE_ARM_EVENT_CAP) {
        s_arm_event_read_idx = s_arm_event_total - VEHICLE_ARM_EVENT_CAP;
    }
    *out = s_arm_events[s_arm_event_read_idx % VEHICLE_ARM_EVENT_CAP];
    s_arm_event_read_idx++;
    return true;
}

uint32_t Vehicle_GetArmEventCount(void) { return s_arm_event_total; }

bool Vehicle_GetArmEvent(uint32_t idx, Vehicle_ArmEvent_t *out)
{
    if (!out || s_arm_event_total == 0U) return false;
    uint32_t count = s_arm_event_total < VEHICLE_ARM_EVENT_CAP ? s_arm_event_total : VEHICLE_ARM_EVENT_CAP;
    if (idx >= count) return false;
    uint32_t start = s_arm_event_total > VEHICLE_ARM_EVENT_CAP ? (s_arm_event_total - VEHICLE_ARM_EVENT_CAP) : 0U;
    *out = s_arm_events[(start + idx) % VEHICLE_ARM_EVENT_CAP];
    return true;
}

int32_t Vehicle_GetSessionDistanceMm(void)
{
    return s_session_dist_active ? s_session_dist_mm : 0;
}

static Vehicle_Status_t vehicle_process_step(uint32_t current_tick_ms)
{
    (void)current_tick_ms;

    /* ====================================================================== */
    /* 1. Process Asynchronous Inbound CAN System Requests                    */
    /* ====================================================================== */
    if (CAN_Protocol_IsClearFaultRequested())
    {
        CAN_Protocol_ClearFaultRequest();
#ifdef SPEED_CTRL_HW_COMMISSIONING
        if (pb_phase == 1U || pb_phase == 2U) { pi_bench_end("CLEAR_REQUEST_DURING_TEST"); return VEHICLE_STATUS_OK; }
#endif
        if (Safety_RequestClearFault())
        {
            if (s_vehicle_state == VEHICLE_STATE_ESTOP || s_vehicle_state == VEHICLE_STATE_FAULT)
            {
                Vehicle_Disarm();
                s_last_transition_reason = "FAULT_CLEARED_DISARMED";
                return VEHICLE_STATUS_OK;
            }
        }
    }

    if (CAN_Protocol_IsDisarmRequested())
    {
        CAN_Protocol_ClearDisarmRequest();
        Vehicle_Disarm();
        s_last_transition_reason = "CAN_DISARM_REQUEST";
        return VEHICLE_STATUS_OK;
    }

    if (CAN_Protocol_IsArmRequested())
    {
        CAN_Protocol_ClearArmRequest();
        if (s_vehicle_state == VEHICLE_STATE_DISARMED)
        {
            Vehicle_Arm();
            return VEHICLE_STATUS_OK;
        }
    }

    /* ====================================================================== */
    /* 3. Global Emergency Stop Precedence Check                              */
    /* ====================================================================== */
    if (Safety_IsEStopActive())
    {
        if (s_vehicle_state != VEHICLE_STATE_ESTOP)
        {
            cancel_distance_task(DISTANCE_REASON_ESTOP, current_tick_ms);
            s_vehicle_state = VEHICLE_STATE_ESTOP;
            s_last_transition_reason = "ESTOP_LATCHED";
#ifdef SPEED_CTRL_HW_COMMISSIONING
            if (pb_phase == 1U || pb_phase == 2U) { pb_phase = 3U; pb_reason = "ESTOP"; }
#endif
            velocity_reset();
            Motor_Stop();
            Servo_Disable(); /* Conservative: do not steer during emergency. */
        }
        return VEHICLE_STATUS_ESTOP_ACTIVE;
    }

#ifdef SPEED_CTRL_HW_COMMISSIONING
    if (pi_bench_step(current_tick_ms)) return VEHICLE_STATUS_OK;
#endif

    /* One task slot only. A received distance frame is consumed exactly once;
     * no reset/reconnect path restores it. Legacy DLC=7 frames decode for
     * compatibility but have no sequence and are never executed. */
    CAN_DistanceCommand_t distance_command = {0};
    if (CAN_Protocol_TakeDistanceCommand(&distance_command))
    {
        const bool is_pwm = (distance_command.control_mode == CAN_DISTANCE_MODE_PWM);
        if (distance_task_active()) {
            reject_distance_command(&distance_command, DISTANCE_REASON_BUSY);
        } else if (!distance_command.has_sequence || distance_command.distance_mm <= 0 ||
                   (is_pwm && distance_command.target_duty_pct == 0U) ||
                   (!is_pwm && distance_command.cruise_speed_mms <= 0)) {
            reject_distance_command(&distance_command, DISTANCE_REASON_INVALID_PARAM);
        } else {
            CAN_DriveCommand_t prior_drive = {0};
            bool have_prior_drive = CAN_Protocol_GetLatestCommand(&prior_drive) == CAN_STATUS_OK;
            bool manual_motion_requested = have_prior_drive && prior_drive.is_fresh &&
                (prior_drive.direction == 1U || prior_drive.direction == 2U) &&
                prior_drive.speed_duty > 0U;
            if (manual_motion_requested) {
                reject_distance_command(&distance_command, DISTANCE_REASON_NOT_READY);
            } else {
                s_distance_sequence = distance_command.sequence_num;
                s_distance_drive_sequence_valid = have_prior_drive;
                s_distance_drive_sequence_baseline = prior_drive.sequence_num;
                DistanceController_Command_t request = {
                    .sequence = distance_command.sequence_num,
                    .direction = distance_command.direction,
                    .control_mode = is_pwm ? DISTANCE_CTRL_MODE_PWM : DISTANCE_CTRL_MODE_VELOCITY,
                    .target_duty_pct = distance_command.target_duty_pct,
                    .steer_angle_ddeg = 0,
                    .rx_tick_ms = distance_command.rx_timestamp_ms,
                    .distance_mm = (uint32_t)distance_command.distance_mm,
                    .speed_mms = is_pwm ? 0U : (uint32_t)distance_command.cruise_speed_mms
                };
                DistanceController_Input_t input = distance_input(current_tick_ms);
                if (DistanceController_Accept(&request, &input)) {
                    s_distance_last_status_state = 0xFFU;
                    s_distance_last_status_reason = 0xFFU;
                    s_distance_last_speed_req_id = 0U;
                    s_distance_last_speed_result = CAN_SPEED_ACK_BASELINE;
                    s_distance_last_speed_reject_reason = 0U;
                    send_distance_status(current_tick_ms, true);
                } else {
                    DistanceController_Output_t rejected = DistanceController_GetOutput();
                    reject_distance_command(&distance_command, rejected.reason);
                }
            }
        }
    }

    CAN_DistanceCancel_t idle_cancel = {0};
    if (!distance_task_active()) (void)CAN_Protocol_TakeDistanceCancel(&idle_cancel);
    if (distance_task_active()) {
        apply_distance_task(current_tick_ms);
        return s_vehicle_state == VEHICLE_STATE_FAULT ? VEHICLE_STATUS_ERROR : VEHICLE_STATUS_OK;
    }

    /* ====================================================================== */
    /* 4. State-Specific Coordination Logic                                   */
    /* ====================================================================== */
    switch (s_vehicle_state)
    {
        case VEHICLE_STATE_INIT:
        {
            Motor_Stop();
            Servo_Disable();
            s_vehicle_state = VEHICLE_STATE_DISARMED;
            s_last_transition_reason = "INVALID_STATE_SAFE_DISARM";
            break;
        }

        case VEHICLE_STATE_DISARMED:
        {
            /* Strictly prevent actuator activity while DISARMED */
            Motor_Stop();
            Servo_Disable();
            break;
        }

        case VEHICLE_STATE_ESTOP:
        {
            /* Latched E-Stop: Motor must remain stopped */
            Motor_Stop();
            break;
        }

        case VEHICLE_STATE_FAULT:
        {
            /* Fault state: Motor stopped. Transitions to DISARMED when healthy */
            Motor_Stop();
            Servo_Disable();
            /* Latched until explicit CLEAR_FAULT or DISARM; recovery never arms. */
            break;
        }

        case VEHICLE_STATE_READY:
        case VEHICLE_STATE_MANUAL_FORWARD:
        case VEHICLE_STATE_MANUAL_REVERSE:
        case VEHICLE_STATE_MANUAL_STOP:
        {
            /* 4.1. Link Health Verification */
            if (CAN_Protocol_GetLinkState() != CAN_LINK_CONNECTED)
            {
                Vehicle_Disarm();
                s_vehicle_state = VEHICLE_STATE_FAULT;
                s_last_transition_reason = "CAN_LINK_LOST";
                return VEHICLE_STATUS_TIMEOUT;
            }

            uint8_t critical_faults = Safety_GetFaultFlags() & (uint8_t)~SAFETY_FAULT_CMD_TIMEOUT;
            if (critical_faults != SAFETY_FAULT_NONE)
            {
                Vehicle_Disarm();
                s_vehicle_state = VEHICLE_STATE_FAULT;
                s_last_transition_reason = "CRITICAL_FAULT";
                return VEHICLE_STATUS_ERROR;
            }
            /* 4.2. Hold-to-drive Command Timeout Check (> 200 ms) */
            if (Safety_IsCommandTimedOut() || !CAN_Protocol_IsCommandFresh())
            {
                /* Observe-only evidence freeze: must precede Vehicle_Disarm()/Invalidate. No decision uses it. */
                if (s_vehicle_state == VEHICLE_STATE_MANUAL_FORWARD || s_vehicle_state == VEHICLE_STATE_MANUAL_REVERSE)
                    CAN_Protocol_FreezeTimeoutEvidence(current_tick_ms);
                /* When command expires, MUST stop motor immediately in coordination loop */
                velocity_reset();
                Motor_Stop();
                if (s_vehicle_state == VEHICLE_STATE_MANUAL_FORWARD ||
                    s_vehicle_state == VEHICLE_STATE_MANUAL_REVERSE)
                {
                    Vehicle_Disarm();
                    s_vehicle_state = VEHICLE_STATE_FAULT;
                    s_last_transition_reason = "DRIVE_COMMAND_TIMEOUT";
                }
                return VEHICLE_STATUS_TIMEOUT;
            }

            /* 4.3. Process Fresh Drive Command */
            CAN_DriveCommand_t cmd;
#ifdef SPEED_CTRL_ENGINEERING
            /* Snapshot STOP count with the latest command; a subsequent refresh cannot hide STOP. */
            const uint32_t primask = __get_PRIMASK(); __disable_irq();
            const CAN_Status_t got_command = CAN_Protocol_GetLatestCommand(&cmd);
            const uint32_t stop_count = CAN_Protocol_GetAcceptedStopCount();
            __set_PRIMASK(primask);
            if (s_eng_running) {
                if ((CAN_Protocol_GetFaultFlags() & (uint8_t)~CAN_FAULT_FLAG_CMD_TIMEOUT) != 0U || !Encoder_IsFeedbackValid()) {
                    Vehicle_Disarm(); s_last_transition_reason = "VELOCITY_ENGINEERING_INTERLOCK"; return VEHICLE_STATUS_ERROR;
                }
                if (stop_count != s_eng_stop_count || current_tick_ms - s_eng_started >= VELOCITY_ENGINEERING_MS) {
                    velocity_reset(); Motor_Stop(); s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
                    s_last_transition_reason = "VELOCITY_ENGINEERING_STOP_KEEP_ARM"; return VEHICLE_STATUS_OK;
                }
            }
            if (got_command == CAN_STATUS_OK)
#else
            if (CAN_Protocol_GetLatestCommand(&cmd) == CAN_STATUS_OK)
#endif
            {
                /* Validate sequence number (reject duplicate retransmissions) */
                const bool new_command = Safety_ValidateSequenceNumber(cmd.sequence_num);
                if (!new_command && cmd.speed_mode != CAN_DRIVE_MODE_VELOCITY) return VEHICLE_STATUS_OK;

                /* Apply steering only once per fresh accepted command. A duplicate velocity
                 * snapshot may still drive the PI tick using current encoder feedback. */
                if (new_command) Servo_SetAngle((float)cmd.steer_angle_ddeg / 10.0f);

                /* 4.3.2. Update Drivetrain Motor */
                if (cmd.speed_mode == CAN_DRIVE_MODE_VELOCITY && (cmd.direction == 1U || cmd.direction == 2U) && cmd.speed_duty > 0U)
                {
                    /* Closed-loop physical velocity. speed_duty is only the ESP32-validated duty CEILING.
                     * Any regulator failure stops the motor: there is NO fallback to open-loop PWM. */
                    SpeedController_Input_t sin = {
                        .now_ms = current_tick_ms,
                        .measured_speed_mps = Encoder_GetWheelSpeed(),
                        .encoder_valid = Encoder_IsFeedbackValid() != 0U,
                        .current_duty_pct = Motor_GetCurrentDuty(),
                        .direction = cmd.direction
                    };
#ifdef SPEED_CTRL_ENGINEERING
                    if (!s_eng_running && !cmd.velocity_begin) {
                        /* A stale or legacy refresh is not a start authorization. Never leave
                         * a moving PWM session running behind a velocity frame. */
                        if (Motor_GetCurrentDuty() != 0U || (s_vehicle_state != VEHICLE_STATE_READY &&
                            s_vehicle_state != VEHICLE_STATE_MANUAL_STOP)) Vehicle_Disarm();
                        return VEHICLE_STATUS_OK;
                    }
                    if (!cmd.velocity_v2 || (s_eng_running && new_command && cmd.velocity_begin) ||
                        !VelocityEnvelope_Contains(VelocityEngineering_Limits(cmd.direction), cmd.target_cmps) ||
                        cmd.speed_duty != VELOCITY_DUTY_CEILING_PCT ||
                        (CAN_Protocol_GetFaultFlags() & (uint8_t)~CAN_FAULT_FLAG_CMD_TIMEOUT) != 0U ||
                        !sin.encoder_valid || !isfinite(sin.measured_speed_mps) || sin.measured_speed_mps < -0.05f ||
                        sin.measured_speed_mps > fmaxf(SpeedController_GetOutput().setpoint_mps, (float)cmd.target_cmps / 100.0f) + 0.20f) {
                        Vehicle_Disarm(); s_last_transition_reason = "VELOCITY_ENGINEERING_INTERLOCK"; return VEHICLE_STATUS_ERROR;
                    }
                    if (!s_eng_running && new_command) {
                        if (!Encoder_IsStationary() || sin.current_duty_pct != 0U) {
                            Vehicle_Disarm(); s_last_transition_reason = "VELOCITY_ENGINEERING_NOT_STATIONARY"; return VEHICLE_STATUS_ERROR;
                        }
                        SpeedController_StartHardwareCommissioning(current_tick_ms);
                        s_eng_started = current_tick_ms;
                        s_eng_stop_count = stop_count;
                        s_eng_running = true;
                    }
#endif
                    if (new_command && (s_vel_dir != cmd.direction || s_vel_target_cmps != cmd.target_cmps))
                    {
                        const bool first = s_vel_dir == 0U;
                        if (first) s_vel_duty_tick = current_tick_ms;
                        const bool available = (SpeedController_IsEnabled() || SpeedController_IsNominalBounded()) &&
                            VelocityEnvelope_Contains(VelocityEnvelope_Limits(cmd.direction), cmd.target_cmps);
                        if ((first && (sin.current_duty_pct != 0U || !Encoder_IsStationary())) ||
                            (!first && s_vel_dir != cmd.direction) || cmd.speed_duty > VELOCITY_DUTY_CEILING_PCT ||
#ifdef SPEED_CTRL_ENGINEERING
                            (!available && !s_eng_running) ||
#else
                            !available ||
#endif
                            !SpeedController_SetTarget((float)cmd.target_cmps / 100.0f, &sin)) {
                            if (SpeedController_GetOutput().state != SPEED_STATE_INHIBITED) SpeedController_RejectTarget();
                        }
                        s_vel_dir = cmd.direction;
                        s_vel_target_cmps = cmd.target_cmps;
                    }
                    SpeedController_Output_t out = SpeedController_Process(&sin);
                    if (out.state != SPEED_STATE_RUNNING)
                    {
#ifdef SPEED_CTRL_ENGINEERING
                        if (s_eng_running) { Vehicle_Disarm(); s_last_transition_reason = "VELOCITY_ENGINEERING_INHIBITED"; return VEHICLE_STATUS_ERROR; }
#endif
                        Motor_Stop();
                        s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
                        s_last_transition_reason = "SPEED_CTRL_INHIBITED";
                    }
                    else
                    {
                        const uint8_t target_duty = out.duty_pct > cmd.speed_duty ? cmd.speed_duty : out.duty_pct;
                        /* Preserve the duty slew used in measured PI trials. Explicit STOP and
                         * fault paths above never wait for a slew to zero. */
                        if (s_vel_applied_duty > cmd.speed_duty) s_vel_applied_duty = cmd.speed_duty;
                        if (current_tick_ms - s_vel_duty_tick >= 40U) {
                            s_vel_duty_tick = current_tick_ms;
                            if (s_vel_applied_duty < target_duty) ++s_vel_applied_duty;
                            else if (s_vel_applied_duty > target_duty)
                                s_vel_applied_duty = s_vel_applied_duty - target_duty > 4 ? (uint8_t)(s_vel_applied_duty - 4U) : target_duty;
                        }
                        const uint8_t duty = s_vel_applied_duty;
                        if (duty == 0U) { Motor_Stop(); }
                        else if (cmd.direction == 1U) { Motor_Forward(duty); }
                        else { Motor_Reverse(duty); }
                        s_vehicle_state = (cmd.direction == 1U) ? VEHICLE_STATE_MANUAL_FORWARD : VEHICLE_STATE_MANUAL_REVERSE;
                        s_last_transition_reason = "DRIVE_VELOCITY";
                    }
                }
                else if (s_vel_dir != 0U && cmd.speed_duty > 0U && (cmd.direction == 1U || cmd.direction == 2U))
                {
                    SpeedController_RejectTarget(); /* Mode changes require an explicit STOP. */
                    Motor_Stop();
                    s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
                    s_last_transition_reason = "SPEED_CTRL_MODE_STOP_FIRST";
                }
                else if (cmd.direction == 1U && cmd.speed_duty > 0U)
                {
                    velocity_reset();
                    Motor_Forward(cmd.speed_duty);
                    s_vehicle_state = VEHICLE_STATE_MANUAL_FORWARD;
                    s_last_transition_reason = "DRIVE_FORWARD";
                }
                else if (cmd.direction == 2U && cmd.speed_duty > 0U)
                {
                    velocity_reset();
                    Motor_Reverse(cmd.speed_duty);
                    s_vehicle_state = VEHICLE_STATE_MANUAL_REVERSE;
                    s_last_transition_reason = "DRIVE_REVERSE";
                }
                else
                {
                    /* Direction 0 (Stop/Coast), Direction 3 (Brake policy = Coast), or Duty 0 */
                    velocity_reset();
                    Motor_Stop();
                    s_vehicle_state = VEHICLE_STATE_MANUAL_STOP;
                    s_last_transition_reason = "DRIVE_STOP";
                }
            }
            break;
        }

        default:
        {
            Motor_Stop();
            Servo_Disable();
            s_vehicle_state = VEHICLE_STATE_DISARMED;
            break;
        }
    }

    return VEHICLE_STATUS_OK;
}

Vehicle_Status_t Vehicle_Process(uint32_t current_tick_ms)
{
    Vehicle_Status_t st = vehicle_process_step(current_tick_ms);
    update_session_distance();
    record_arm_event_if_changed(current_tick_ms);
    return st;
}
