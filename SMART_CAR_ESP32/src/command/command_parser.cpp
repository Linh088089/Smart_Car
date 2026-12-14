/**
  ******************************************************************************
  * @file    command_parser.cpp
  * @brief   Command Parser, Validator & Controller Safety Implementation
  ******************************************************************************
  */

#include "../../../shared/velocity_envelope.h"
#include "diag/flight_recorder.h"
#include "command/command_parser.h"
#include "can_gateway/can_gateway.h"
#include <ArduinoJson.h>
#include <string.h>
#include <math.h>

// Millis may be sampled by the loop just before an async callback timestamps an event.
// Treat a small future delta as zero elapsed time while preserving uint32_t wraparound.
static uint32_t elapsed_ms(uint32_t now, uint32_t then)
{
    const uint32_t delta = now - then;
    return delta <= 0x7fffffffUL ? delta : 0U;
}

static bool claim_control_at(uint32_t id, uint32_t now);

static uint8_t s_pending_estop_action = 0;
static const char* s_status_error = "OK";
static uint32_t s_session_can_epoch = 0;
/* Set true immediately before an intentional-operator CancelMotion call (DISARM/ESTOP/CLEAR_FAULT)
 * so the kind=3 trigger is suppressed for those paths. CancelMotion resets it to false. */
static uint8_t s_voice_speed_mode;
static bool s_cancel_intentional = false;
static ArmEventRecord_t s_arm_events[ARM_EVENT_LOG_CAP] = {};
static uint32_t s_arm_event_seq = 0U;
static const char* s_arm_first_cause = "NONE";
static bool s_arm_first_cause_latched = false;
static ControllerDiagnostics_t s_controller_diagnostics = {};
static ControllerState_t s_ctrl_state = {
    .active_controller_id = 0,
    .last_command_time_ms = 0,
    .last_client_activity_ms = 0,
    .last_ping_time_ms = 0,
    .is_holding_drive = false,
    .is_test_mode_safe = true, /* TASK 07 default: SAFE MODE (no live motor CAN drive) */
    .arm_pending = false,
    .armed_session = false,
    .stop_required = true,
    .arm_request_ms = 0,
    .last_stop_attempt_ms = 0,
    .arm_baseline_counter = 0,
    .sequence_initialized = false,
    .last_sequence = 0,
    .active_dir = DRIVE_DIR_STOP,
    .active_throttle = 0,
    .active_steer = 0
};

static void record_arm_event(uint32_t now, bool prev_armed, bool new_armed, const char* reason)
{
    if (prev_armed == new_armed && new_armed) return;
    bool is_first = false;
    if (new_armed && !prev_armed) {
        s_arm_first_cause_latched = false;
        s_arm_first_cause = "ARM_ACCEPTED";
        is_first = true;
    } else if (!s_arm_first_cause_latched) {
        s_arm_first_cause_latched = true;
        s_arm_first_cause = (reason && reason[0]) ? reason : "UNKNOWN";
        is_first = true;
    }
    const TelemetryData_t& tel = CanGateway_GetTelemetry();
    ArmEventRecord_t ev = {};
    ev.timestamp_ms = now;
    ev.seq = ++s_arm_event_seq;
    ev.ctrl_id = s_ctrl_state.active_controller_id;
    ev.drive_age_ms = s_ctrl_state.last_command_time_ms ? elapsed_ms(now, s_ctrl_state.last_command_time_ms) : 0U;
    ev.lease_age_ms = s_ctrl_state.motion_last_lease_ms ? elapsed_ms(now, s_ctrl_state.motion_last_lease_ms) : 0U;
    ev.client_age_ms = s_ctrl_state.last_client_activity_ms ? elapsed_ms(now, s_ctrl_state.last_client_activity_ms) : 0U;
    ev.tel_age_ms = tel.system.last_rx_tick_ms ? elapsed_ms(now, tel.system.last_rx_tick_ms) : 0U;
    ev.prev_armed = prev_armed ? 1U : 0U;
    ev.new_armed = new_armed ? 1U : 0U;
    ev.is_first_cause = is_first ? 1U : 0U;
    ev.veh_state = tel.system.vehicle_state_valid ? tel.system.vehicle_state : 0xFFU;
    ev.fault_flags = tel.system.fault_flags;
    ev.motion_active = s_ctrl_state.motion_active ? 1U : 0U;
    ev.motion_seq = s_ctrl_state.motion_sequence;
    ev.first_cause = s_arm_first_cause;
    ev.reason = (reason && reason[0]) ? reason : "UNKNOWN";
    s_arm_events[(ev.seq - 1U) % ARM_EVENT_LOG_CAP] = ev;
}

void CommandParser_Init(bool safe_mode_enabled)
{
    s_pending_estop_action = 0;
    s_status_error = "OK";
    memset(&s_controller_diagnostics, 0, sizeof(s_controller_diagnostics));
    memset(&s_ctrl_state, 0, sizeof(s_ctrl_state));
    s_ctrl_state.stop_required = true;
    s_ctrl_state.active_controller_id = 0;
    s_ctrl_state.last_command_time_ms = 0;
    s_ctrl_state.last_ping_time_ms = 0;
    s_ctrl_state.is_holding_drive = false;
    s_ctrl_state.is_test_mode_safe = safe_mode_enabled;
    s_ctrl_state.active_dir = DRIVE_DIR_STOP;
    s_ctrl_state.active_throttle = 0;
    s_ctrl_state.active_steer = 0;
    s_ctrl_state.motion_active = false;
    s_ctrl_state.motion_status_seen = false;
    s_ctrl_state.motion_sequence = 0U;
    s_ctrl_state.motion_lease_counter = 0U;
    s_ctrl_state.motion_direction = 0U;
    s_ctrl_state.motion_speed_mode = 0U;
    s_ctrl_state.motion_speed_or_duty = 0U;
    s_ctrl_state.motion_started_ms = 0U;
    s_ctrl_state.motion_last_lease_ms = 0U;
    s_ctrl_state.motion_last_status_ms = 0U;
    s_ctrl_state.motion_request_sequence_initialized = false;
    s_ctrl_state.last_motion_request_sequence = 0U;
    s_ctrl_state.next_motion_sequence = 0U;
}

bool CommandParser_ParseJSON(const char* json_str, size_t len, uint32_t client_id, ParsedCommand_t* out_cmd)
{
    if (out_cmd == nullptr || json_str == nullptr || len == 0 || len > CMD_MAX_PAYLOAD_LEN) {
        if (out_cmd) {
            out_cmd->is_valid = false;
            strncpy(out_cmd->error_msg, "Payload null or length exceeded 512B", sizeof(out_cmd->error_msg));
        }
        return false;
    }

    memset(out_cmd, 0, sizeof(ParsedCommand_t));
    out_cmd->client_id = client_id;

    /* Parse JSON using StaticJsonDocument */
    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson(doc, json_str, len);
    if (err) {
        out_cmd->is_valid = false;
        snprintf(out_cmd->error_msg, sizeof(out_cmd->error_msg), "JSON parse error: %s", err.c_str());
        return false;
    }

    if (!doc.is<JsonObject>()) { strncpy(out_cmd->error_msg, "JSON root must be object", sizeof(out_cmd->error_msg)); return false; }

    /* 1. Check for Ping packet: {"type": "PING", "tick": 123456} */
    if (doc.containsKey("type") && doc["type"].is<const char*>()) {
        const char* type_str = doc["type"];
        if (strcmp(type_str, "PING") == 0) {
            out_cmd->type = CMD_TYPE_PING;
            out_cmd->ping_tick = doc["tick"] | 0U;
            out_cmd->is_valid = true;
            return true;
        }
    }

    /* 2. Check for Command packet: {"cmd": "..."} */
    if (!doc.containsKey("cmd") || !doc["cmd"].is<const char*>()) {
        out_cmd->is_valid = false;
        strncpy(out_cmd->error_msg, "Missing or invalid 'cmd' field", sizeof(out_cmd->error_msg));
        return false;
    }

    const char* cmd_str = doc["cmd"];
    out_cmd->has_sequence = doc["seq"].is<uint32_t>();
    out_cmd->sequence_num = doc["seq"] | 0U;
    out_cmd->timestamp_ms = doc["timestamp"] | 0U;

    /* A. DRIVE COMMAND */
    if (strcmp(cmd_str, "DRIVE") == 0 || strcmp(cmd_str, "VOICE_DRIVE") == 0) {
        out_cmd->type = CMD_TYPE_DRIVE;
        out_cmd->voice_session = strcmp(cmd_str, "VOICE_DRIVE") == 0;
        if (out_cmd->voice_session) {
            if (!doc["voice_session_id"].is<uint32_t>() || !doc["voice_begin"].is<bool>() ||
                !doc["voice_deadline_ms"].is<uint16_t>()) {
                strncpy(out_cmd->error_msg, "Invalid voice session fields", sizeof(out_cmd->error_msg));
                return false;
            }
            out_cmd->voice_session_id = doc["voice_session_id"].as<uint32_t>();
            out_cmd->voice_begin = doc["voice_begin"].as<bool>();
            out_cmd->voice_deadline_ms = doc["voice_deadline_ms"].as<uint16_t>();
        } else if (doc.containsKey("voice_session") || doc.containsKey("voice_session_id") ||
                   doc.containsKey("voice_begin") || doc.containsKey("voice_deadline_ms")) {
            strncpy(out_cmd->error_msg, "Voice fields require VOICE_DRIVE", sizeof(out_cmd->error_msg));
            return false;
        }

        if (!out_cmd->has_sequence) { strncpy(out_cmd->error_msg, "DRIVE requires uint32 seq", sizeof(out_cmd->error_msg)); return false; }
        /* Validate direction string */
        if (!doc.containsKey("dir") || !doc["dir"].is<const char*>()) {
            out_cmd->is_valid = false;
            strncpy(out_cmd->error_msg, "DRIVE requires string 'dir'", sizeof(out_cmd->error_msg));
            return false;
        }
        const char* dir_str = doc["dir"];
        if (strcmp(dir_str, "FORWARD") == 0) {
            out_cmd->direction = DRIVE_DIR_FORWARD;
        } else if (strcmp(dir_str, "REVERSE") == 0) {
            out_cmd->direction = DRIVE_DIR_REVERSE;
        } else if (strcmp(dir_str, "STOP") == 0) {
            out_cmd->direction = DRIVE_DIR_STOP;
        } else if (strcmp(dir_str, "BRAKE") == 0) {
            out_cmd->direction = DRIVE_DIR_BRAKE;
        } else {
            out_cmd->is_valid = false;
            snprintf(out_cmd->error_msg, sizeof(out_cmd->error_msg), "Unknown direction: %s", dir_str);
            return false;
        }

        /* Validate throttle */
        if (!doc.containsKey("throttle") || !doc["throttle"].is<int>()) {
            out_cmd->is_valid = false;
            strncpy(out_cmd->error_msg, "DRIVE requires integer 'throttle'", sizeof(out_cmd->error_msg));
            return false;
        }
        int throttle = doc["throttle"].as<int>();
        if (throttle < 0 || throttle > 100) {
            out_cmd->is_valid = false;
            snprintf(out_cmd->error_msg, sizeof(out_cmd->error_msg), "Throttle out of range: %d", throttle);
            return false;
        }
        out_cmd->throttle_pct = (uint8_t)throttle;

        /* Optional speed mode (Group C). Absent => PWM, exactly as before. VELOCITY only for voice sessions. */
        out_cmd->speed_mode = 0U;
        out_cmd->target_cmps = 0U;
        if (doc.containsKey("speed_mode")) {
            if (!doc["speed_mode"].is<const char*>()) { strncpy(out_cmd->error_msg, "Invalid speed_mode", sizeof(out_cmd->error_msg)); return false; }
            const char* mode = doc["speed_mode"];
            if (strcmp(mode, "VELOCITY") == 0) {
                if (!out_cmd->voice_session || (out_cmd->direction != DRIVE_DIR_FORWARD && out_cmd->direction != DRIVE_DIR_REVERSE) ||
                    throttle == 0 || !doc["target_cmps"].is<int>()) {
                    strncpy(out_cmd->error_msg, "VELOCITY needs voice drive, dir, ceiling, target_cmps", sizeof(out_cmd->error_msg));
                    return false;
                }
                int cmps = doc["target_cmps"].as<int>();
                if (cmps < (int)VELOCITY_WIRE_MIN_CMPS || cmps > (int)VELOCITY_WIRE_MAX_CMPS) { strncpy(out_cmd->error_msg, "target_cmps out of range", sizeof(out_cmd->error_msg)); return false; }
                out_cmd->speed_mode = 1U;
                out_cmd->target_cmps = (uint16_t)cmps;
            } else if (strcmp(mode, "PWM") != 0 || doc.containsKey("target_cmps")) {
                strncpy(out_cmd->error_msg, "Unknown speed_mode", sizeof(out_cmd->error_msg));
                return false;
            }
        } else if (doc.containsKey("target_cmps")) {
            strncpy(out_cmd->error_msg, "target_cmps requires speed_mode", sizeof(out_cmd->error_msg));
            return false;
        }

        /* Validate steering */
        if (!doc.containsKey("steer_ddeg") || !doc["steer_ddeg"].is<int>()) {
            out_cmd->is_valid = false;
            strncpy(out_cmd->error_msg, "DRIVE requires integer 'steer_ddeg'", sizeof(out_cmd->error_msg));
            return false;
        }
        int steer = doc["steer_ddeg"].as<int>();
        /* Clamp to Web UI spec +/- 350 deci-degrees, hard clamp +/-450 */
        if (steer < -CMD_STEER_HARD_LIMIT_DDEG) steer = -CMD_STEER_HARD_LIMIT_DDEG;
        if (steer > CMD_STEER_HARD_LIMIT_DDEG) steer = CMD_STEER_HARD_LIMIT_DDEG;
        out_cmd->steer_ddeg = (int16_t)steer;

        out_cmd->is_valid = true;
        return true;
    }

    /* B. STOP COMMAND */
    if (strcmp(cmd_str, "STOP") == 0) {
        out_cmd->type = CMD_TYPE_STOP;
        out_cmd->direction = DRIVE_DIR_STOP;
        out_cmd->throttle_pct = 0;
        out_cmd->steer_ddeg = 0;
        out_cmd->is_valid = true;
        return true;
    }

    /* C. EMERGENCY STOP COMMAND */
    if (strcmp(cmd_str, "ESTOP") == 0) {
        out_cmd->type = CMD_TYPE_ESTOP;
        const char* action = doc["action"] | "HALT_NOW";
        if (strcmp(action, "COAST") == 0) {
            out_cmd->estop_action = 0x01;
        } else if (strcmp(action, "BRAKE") == 0) {
            out_cmd->estop_action = 0x02;
        } else {
            out_cmd->estop_action = 0xFF; /* HARD_SHUTDOWN / HALT_NOW */
        }
        out_cmd->is_valid = true;
        return true;
    }

    /* D. DISTANCE RUN COMMAND */
    if (strcmp(cmd_str, "DISTANCE_RUN") == 0 || strcmp(cmd_str, "MOVE") == 0) {
        out_cmd->type = CMD_TYPE_DISTANCE_RUN;
        if (!out_cmd->has_sequence) {
            strncpy(out_cmd->error_msg, "DISTANCE_RUN requires uint32 seq", sizeof(out_cmd->error_msg));
            return false;
        }
        if (!doc["distance_mm"].is<int32_t>()) {
            strncpy(out_cmd->error_msg, "DISTANCE_RUN requires integer distance_mm", sizeof(out_cmd->error_msg));
            return false;
        }
        out_cmd->distance_mm = doc["distance_mm"].as<int32_t>();
        const char* mode_str = doc["mode"].is<const char*>() ? doc["mode"].as<const char*>() : nullptr;
        if (mode_str != nullptr && strcmp(mode_str, "PWM") == 0) {
            if (!doc["duty_pct"].is<int32_t>()) {
                strncpy(out_cmd->error_msg, "DISTANCE_RUN PWM requires integer duty_pct", sizeof(out_cmd->error_msg));
                return false;
            }
            const int32_t duty = doc["duty_pct"].as<int32_t>();
            if (duty < CAN_GW_MOTION_MIN_PWM_PCT || duty > CAN_GW_MOTION_MAX_PWM_PCT) {
                strncpy(out_cmd->error_msg, "DISTANCE_RUN duty_pct out of range", sizeof(out_cmd->error_msg));
                return false;
            }
            out_cmd->distance_is_pwm = true;
            out_cmd->distance_duty_pct = (uint8_t)duty;
            out_cmd->cruise_speed_mms = 0;
        } else {
            if (mode_str != nullptr && strcmp(mode_str, "VELOCITY") != 0) {
                strncpy(out_cmd->error_msg, "Unknown distance mode", sizeof(out_cmd->error_msg));
                return false;
            }
            if (!doc["speed_mms"].is<int16_t>()) {
                strncpy(out_cmd->error_msg, "DISTANCE_RUN VELOCITY requires integer speed_mms", sizeof(out_cmd->error_msg));
                return false;
            }
            out_cmd->distance_is_pwm = false;
            out_cmd->distance_duty_pct = 0U;
            out_cmd->cruise_speed_mms = doc["speed_mms"].as<int16_t>();
        }
        if (!doc["dir"].is<const char*>()) {
            strncpy(out_cmd->error_msg, "DISTANCE_RUN requires dir FORWARD or REVERSE", sizeof(out_cmd->error_msg));
            return false;
        }
        const char* d = doc["dir"];
        if (strcmp(d, "REVERSE") == 0) out_cmd->direction = DRIVE_DIR_REVERSE;
        else if (strcmp(d, "FORWARD") == 0) out_cmd->direction = DRIVE_DIR_FORWARD;
        else {
            strncpy(out_cmd->error_msg, "Unknown distance direction", sizeof(out_cmd->error_msg));
            return false;
        }
        out_cmd->is_valid = true;
        return true;
    }

    /* D2. DISTANCE_UPDATE_SPEED — live PWM / PI velocity update for active distance mission */
    if (strcmp(cmd_str, "DISTANCE_UPDATE_SPEED") == 0) {
        out_cmd->type = CMD_TYPE_DISTANCE_UPDATE_SPEED;
        if (!out_cmd->has_sequence) {
            strncpy(out_cmd->error_msg, "DISTANCE_UPDATE_SPEED requires uint32 seq", sizeof(out_cmd->error_msg));
            return false;
        }
        const char* mode_str = doc["mode"].is<const char*>() ? doc["mode"].as<const char*>() : nullptr;
        if (mode_str != nullptr && strcmp(mode_str, "PWM") == 0) {
            if (!doc["duty_pct"].is<int32_t>()) {
                strncpy(out_cmd->error_msg, "DISTANCE_UPDATE_SPEED PWM requires duty_pct", sizeof(out_cmd->error_msg));
                return false;
            }
            const int32_t duty = doc["duty_pct"].as<int32_t>();
            if (duty < CAN_GW_MOTION_MIN_PWM_PCT || duty > CAN_GW_MOTION_MAX_PWM_PCT) {
                strncpy(out_cmd->error_msg, "DISTANCE_UPDATE_SPEED duty_pct out of range", sizeof(out_cmd->error_msg));
                return false;
            }
            out_cmd->distance_is_pwm = true;
            out_cmd->distance_duty_pct = (uint8_t)duty;
            out_cmd->cruise_speed_mms = 0;
        } else if (mode_str != nullptr && strcmp(mode_str, "VELOCITY") == 0) {
            if (!doc["speed_mms"].is<int16_t>()) {
                strncpy(out_cmd->error_msg, "DISTANCE_UPDATE_SPEED VELOCITY requires speed_mms", sizeof(out_cmd->error_msg));
                return false;
            }
            const int16_t spd = doc["speed_mms"].as<int16_t>();
            if (spd < CAN_GW_MOTION_MIN_SPEED_MMS || spd > CAN_GW_MOTION_MAX_SPEED_MMS || (spd % 10) != 0) {
                strncpy(out_cmd->error_msg, "DISTANCE_UPDATE_SPEED speed_mms out of range", sizeof(out_cmd->error_msg));
                return false;
            }
            out_cmd->distance_is_pwm = false;
            out_cmd->distance_duty_pct = 0U;
            out_cmd->cruise_speed_mms = spd;
        } else {
            strncpy(out_cmd->error_msg, "DISTANCE_UPDATE_SPEED requires mode PWM or VELOCITY", sizeof(out_cmd->error_msg));
            return false;
        }
        out_cmd->is_valid = true;
        return true;
    }

    /* E. ARM / DISARM / CLEAR_FAULT COMMANDS */
    if (strcmp(cmd_str, "ARM") == 0) {
        out_cmd->type = CMD_TYPE_ARM;
        out_cmd->is_valid = true;
        return true;
    }
    if (strcmp(cmd_str, "DISARM") == 0) {
        out_cmd->type = CMD_TYPE_DISARM;
        out_cmd->is_valid = true;
        return true;
    }
    if (strcmp(cmd_str, "CLEAR_FAULT") == 0) {
        out_cmd->type = CMD_TYPE_CLEAR_FAULT;
        out_cmd->is_valid = true;
        return true;
    }

    /* F. CONTROLLER OWNERSHIP COMMANDS */
    if (strcmp(cmd_str, "CLAIM_CONTROL") == 0) {
        out_cmd->type = CMD_TYPE_CLAIM_CONTROL;
        out_cmd->is_valid = true;
        return true;
    }
    if (strcmp(cmd_str, "RELEASE_CONTROL") == 0) {
        out_cmd->type = CMD_TYPE_RELEASE_CONTROL;
        out_cmd->is_valid = true;
        return true;
    }

    out_cmd->is_valid = false;
    snprintf(out_cmd->error_msg, sizeof(out_cmd->error_msg), "Unsupported command: %s", cmd_str);
    return false;
}

static const char* s_last_error = "OK";
const char* CommandParser_GetStatusError(void) { return s_status_error; }
const char* CommandParser_GetLastError(void) { return s_last_error; }
static bool reject(const char* reason) { s_last_error = reason; FlightRecorder_RecStr(FR_REJ, 0, reason, 0); return false; }

static const char* motion_reason_name(uint8_t reason)
{
    static const char* const names[] = {
        "NONE", "NOT_CALIBRATED", "BUSY", "INVALID_PARAM", "NOT_READY",
        "ENCODER_INVALID", "CAN_DISCONNECTED", "SERVO_NOT_CENTERED", "SAFETY_FAULT",
        "LEASE_TIMEOUT", "ENCODER_STALE", "ENCODER_STALL", "WRONG_DIRECTION",
        "OVERTIME", "TIMING", "SPEED_INVALID", "MOTOR_ERROR", "CANCELLED",
        "STOP_REQUEST", "DISARM_REQUEST", "ESTOP"
    };
    return reason < (sizeof(names) / sizeof(names[0])) ? names[reason] : "UNKNOWN";
}

static bool execute_distance_run(const ParsedCommand_t* cmd, uint32_t now,
                                 const TelemetryData_t& tel)
{
    if (s_ctrl_state.is_test_mode_safe) return reject("SAFE_MODE");
    if (s_ctrl_state.motion_active) return reject("MOTION_TASK_BUSY");
    if (!s_ctrl_state.armed_session || s_ctrl_state.arm_pending) return reject("NOT_ARMED_READY");
    if (!CanGateway_IsConnected()) return reject("CAN_DISCONNECTED");
    if (!CanGateway_IsTelemetryFresh()) return reject("TELEMETRY_STALE");
    if (CanGateway_IsSTM32EStopped() || (tel.system.fault_flags & (uint8_t)~0x02U))
        return reject("STM32_FAULT");
    if (!tel.system.vehicle_state_valid || (tel.system.vehicle_state != 2U && tel.system.vehicle_state != 5U) ||
        tel.system.servo_state != 2U || !tel.odom.is_fresh || !tel.odom.is_stationary)
        return reject("STM32_NOT_READY_STATIONARY");
    if ((tel.odom.calib_status & 0x01U) == 0U && !VelocityNominal_Status(tel.odom.calib_status))
        return reject("ENCODER_UNCALIBRATED");
    if (tel.motion.is_fresh &&
        (tel.motion.state == MOTION_STATUS_ACCEPTED || tel.motion.state == MOTION_STATUS_RUNNING))
        return reject("STM32_MOTION_TASK_BUSY");
    if (cmd->distance_mm < CAN_GW_MOTION_MIN_DISTANCE_MM ||
        cmd->distance_mm > CAN_GW_MOTION_MAX_DISTANCE_MM ||
        (!cmd->distance_is_pwm && (cmd->cruise_speed_mms < CAN_GW_MOTION_MIN_SPEED_MMS ||
                                   cmd->cruise_speed_mms > CAN_GW_MOTION_MAX_SPEED_MMS ||
                                   !VelocityEnvelope_Contains(VelocityEnvelope_Limits((uint8_t)cmd->direction),
                                                              (uint16_t)(cmd->cruise_speed_mms / 10)))) ||
        (cmd->distance_is_pwm && (cmd->distance_duty_pct < CAN_GW_MOTION_MIN_PWM_PCT ||
                                  cmd->distance_duty_pct > CAN_GW_MOTION_MAX_PWM_PCT)) ||
        (cmd->direction != DRIVE_DIR_FORWARD && cmd->direction != DRIVE_DIR_REVERSE))
        return reject("DISTANCE_PARAM_RANGE");
    if (!cmd->has_sequence) return reject("SEQUENCE_REQUIRED");
    if (s_ctrl_state.motion_request_sequence_initialized) {
        const uint32_t delta = cmd->sequence_num - s_ctrl_state.last_motion_request_sequence;
        if (delta == 0U || delta >= 0x80000000UL) return reject("STALE_MOTION_SEQUENCE");
    }

    const uint8_t can_sequence = (uint8_t)(s_ctrl_state.next_motion_sequence + 1U);
    CanGateway_BeginMotionTask(can_sequence);
    if (!CanGateway_SendDistanceCommand(cmd->distance_mm,
                                        cmd->distance_is_pwm ? (int16_t)cmd->distance_duty_pct : cmd->cruise_speed_mms,
                                        (uint8_t)cmd->direction, can_sequence, cmd->distance_is_pwm))
        return reject("CAN_TX_FAILED");

    s_ctrl_state.motion_active = true;
    s_ctrl_state.motion_status_seen = false;
    s_ctrl_state.motion_sequence = can_sequence;
    s_ctrl_state.motion_lease_counter = 0U;
    s_ctrl_state.motion_direction = (uint8_t)cmd->direction;
    s_ctrl_state.motion_speed_mode = 0U;
    s_ctrl_state.motion_speed_or_duty = 0U;
    s_ctrl_state.motion_started_ms = now;
    s_ctrl_state.motion_last_lease_ms = now;
    s_ctrl_state.motion_last_status_ms = now;
    s_ctrl_state.next_motion_sequence = can_sequence;
    s_ctrl_state.last_motion_request_sequence = cmd->sequence_num;
    s_ctrl_state.motion_request_sequence_initialized = true;
    s_ctrl_state.is_holding_drive = false;
    s_ctrl_state.active_dir = DRIVE_DIR_STOP;
    s_ctrl_state.active_throttle = 0U;

    if (!CanGateway_SendMotionLease(can_sequence, s_ctrl_state.motion_lease_counter, s_ctrl_state.active_steer)) {
        CommandParser_CancelMotion();
        return reject("MOTION_LEASE_TX_FAILED");
    }
    return true; /* ACK only means ESP32 queued DISTANCE_RUN and the first lease. */
}

static bool execute_distance_update_speed(const ParsedCommand_t* cmd, uint32_t now, const TelemetryData_t& tel)
{
    if (!s_ctrl_state.motion_active) return reject("NO_ACTIVE_DISTANCE_MISSION");
    if (s_ctrl_state.is_test_mode_safe) return reject("SAFE_MODE");
    if (!s_ctrl_state.armed_session || s_ctrl_state.arm_pending || !CanGateway_IsSTM32Armed())
        return reject("NOT_ARMED_READY");
    if (CanGateway_IsSTM32EStopped() || (tel.system.fault_flags & (uint8_t)~0x02U) != 0U)
        return reject("STM32_FAULT");
    if (!cmd->has_sequence) return reject("SEQUENCE_REQUIRED");
    if (s_ctrl_state.motion_request_sequence_initialized) {
        const uint32_t delta = cmd->sequence_num - s_ctrl_state.last_motion_request_sequence;
        if (delta == 0U || delta >= 0x80000000UL) return reject("STALE_MOTION_SEQUENCE");
    }
    if (!cmd->distance_is_pwm) {
        const uint8_t flags = tel.odom.calib_status;
        const bool nominal = VelocityNominal_Status(flags);
        if (!tel.odom.is_fresh || (!nominal && (flags & VELOCITY_READY_MASK) != VELOCITY_READY_MASK))
            return reject("VELOCITY_NOT_CALIBRATED");
        if (cmd->cruise_speed_mms < CAN_GW_MOTION_MIN_SPEED_MMS ||
            cmd->cruise_speed_mms > CAN_GW_MOTION_MAX_SPEED_MMS ||
            (cmd->cruise_speed_mms % 10) != 0 ||
            !VelocityEnvelope_Contains(VelocityEnvelope_Limits(s_ctrl_state.motion_direction),
                                       (uint16_t)(cmd->cruise_speed_mms / 10)))
            return reject("VELOCITY_OUTSIDE_AUTHORIZED_ENVELOPE");
    } else if (cmd->distance_duty_pct < CAN_GW_MOTION_MIN_PWM_PCT ||
               cmd->distance_duty_pct > CAN_GW_MOTION_MAX_PWM_PCT) {
        return reject("DISTANCE_PARAM_RANGE");
    }

    const uint8_t next_mode = cmd->distance_is_pwm ? 1U : 2U;
    const uint16_t next_val = cmd->distance_is_pwm ? (uint16_t)cmd->distance_duty_pct : (uint16_t)cmd->cruise_speed_mms;
    const uint8_t next_counter = (uint8_t)(s_ctrl_state.motion_lease_counter + 1U);
    uint8_t next_req_id = (uint8_t)(s_ctrl_state.motion_speed_req_id + 1U);
    if (next_req_id == 0U) next_req_id = 1U;
    if (!CanGateway_SendMotionLease(s_ctrl_state.motion_sequence, next_counter,
                                    s_ctrl_state.active_steer, next_mode, next_val, next_req_id)) {
        return reject("MOTION_LEASE_TX_FAILED");
    }
    s_ctrl_state.motion_speed_mode = next_mode;
    s_ctrl_state.motion_speed_or_duty = next_val;
    s_ctrl_state.motion_speed_req_id = next_req_id;
    s_ctrl_state.motion_lease_counter = next_counter;
    s_ctrl_state.motion_last_lease_ms = now;
    s_ctrl_state.last_motion_request_sequence = cmd->sequence_num;
    return true;
}

static void clear_voice_motion()
{
    s_ctrl_state.voice_motion_active = false;
    s_ctrl_state.voice_deadline_at_ms = 0U;
    s_ctrl_state.voice_deadline_enabled = false;
    // Retain the last admitted ID so STOP/ARM cannot make a BEGIN replay valid.
}

/* End of one bounded voice burst: motor off, but the operator's ARM session and the commanded steering angle stay.
 * Only the drive output is stopped (duty 0 at the SAME steering target), so no DISARM is sent to the STM32 and
 * Servo_Disable() is not triggered. Every genuine safety condition (CAN/telemetry loss, STM32 fault, ownership
 * loss, E-STOP, refresh loss) still goes through CommandParser_CancelMotion() and still disarms. */
static void stop_voice_burst_keep_session()
{
    clear_voice_motion();
    const bool cancel_distance = s_ctrl_state.motion_active;
    const uint8_t motion_sequence = s_ctrl_state.motion_sequence;
    s_ctrl_state.motion_active = false;
    s_ctrl_state.motion_status_seen = false;
    s_ctrl_state.motion_speed_mode = 0U;
    s_ctrl_state.motion_speed_or_duty = 0U;
    s_ctrl_state.is_holding_drive = false;
    s_ctrl_state.active_dir = DRIVE_DIR_STOP;
    s_ctrl_state.active_throttle = 0;
    s_ctrl_state.last_stop_attempt_ms = millis();
    CanGateway_CancelPendingCommands();
    if (cancel_distance) (void)CanGateway_SendMotionCancel(motion_sequence);
    if (!CanGateway_SendDriveCommand(DRIVE_DIR_STOP, 0, s_ctrl_state.active_steer)) {
        CommandParser_CancelMotion();   /* cannot even send the stop frame: fail safe */
        s_status_error = s_last_error = "CAN_TX_FAILED";
    }
}

static bool expire_voice_motion(uint32_t now)
{
    if (!s_ctrl_state.voice_motion_active || !s_ctrl_state.voice_deadline_enabled ||
        (uint32_t)(now - s_ctrl_state.voice_deadline_at_ms) >= 0x80000000UL) return false;
    stop_voice_burst_keep_session();
    if (s_ctrl_state.armed_session) s_status_error = s_last_error = "VOICE_DEADLINE_EXPIRED";
    return true;
}

void CommandParser_CancelMotion(void)
{
    const uint32_t cancel_now = millis();
    const bool prev_armed = s_ctrl_state.armed_session;
    FlightRecorder_RecStr(FR_CANCEL, prev_armed ? 1 : 0, s_status_error, 0);
    if (prev_armed || s_ctrl_state.arm_pending || s_ctrl_state.motion_active) {
        record_arm_event(cancel_now, prev_armed, false, s_cancel_intentional ? "OPERATOR_CANCEL" : s_status_error);
    }
    /* kind=3: unexpected motion cancellation while armed.  Intentional operator
     * commands (DISARM, ESTOP, CLEAR_FAULT) mark s_cancel_intentional before calling
     * here so an ordinary DISARM does not consume the dedicated unexpected-fault
     * capture slot.  Unexpected paths (DRIVE_TIMEOUT keep-ARM stop, CLIENT_TIMEOUT,
     * ownership loss, CAN fault during motion, queue overflow) still trigger kind=3;
     * a scheduling-stall cancel is normally caught first by the kind=4 armed-gap
     * trigger.  The recorder is diagnostic only — this changes no safety behavior. */
    const bool intentional = s_cancel_intentional;
    s_cancel_intentional = false;
    if (s_ctrl_state.armed_session && !intentional) FlightRecorder_Trigger(3);
    clear_voice_motion();
    const bool cancel_distance = s_ctrl_state.motion_active;
    const uint8_t motion_sequence = s_ctrl_state.motion_sequence;
    s_ctrl_state.motion_active = false;
    s_ctrl_state.motion_status_seen = false;
    s_ctrl_state.motion_speed_mode = 0U;
    s_ctrl_state.motion_speed_or_duty = 0U;
    s_ctrl_state.is_holding_drive = false;
    s_ctrl_state.active_dir = DRIVE_DIR_STOP;
    s_ctrl_state.active_throttle = 0;
    s_ctrl_state.arm_pending = false;
    s_ctrl_state.armed_session = false;
    s_ctrl_state.stop_required = true;
    s_ctrl_state.last_stop_attempt_ms = millis();
    if (!s_ctrl_state.is_test_mode_safe) {
        CanGateway_CancelPendingCommands();
        /* Flush queued low-priority motion and lease frames before cancel/STOP. */
        if (cancel_distance) (void)CanGateway_SendMotionCancel(motion_sequence);
        (void)CanGateway_SendStop();
        (void)CanGateway_SendDisarmCommand();
    }
}

void CommandParser_StopMotionKeepArmed(void)
{
    clear_voice_motion();
    const bool cancel_distance = s_ctrl_state.motion_active;
    const uint8_t motion_sequence = s_ctrl_state.motion_sequence;
    s_ctrl_state.motion_active = false;
    s_ctrl_state.motion_status_seen = false;
    s_ctrl_state.motion_speed_mode = 0U;
    s_ctrl_state.motion_speed_or_duty = 0U;
    s_ctrl_state.is_holding_drive = false;
    s_ctrl_state.active_dir = DRIVE_DIR_STOP;
    s_ctrl_state.active_throttle = 0;
    s_ctrl_state.last_stop_attempt_ms = millis();
    CanGateway_CancelPendingCommands();
    if (cancel_distance) (void)CanGateway_SendMotionCancel(motion_sequence);
    (void)CanGateway_SendStop();
}

bool CommandParser_Execute(const ParsedCommand_t* cmd, uint32_t now)
{
    s_last_error = "OK";
    if (!cmd || !cmd->is_valid) return reject("INVALID_COMMAND");
    if (cmd->type == CMD_TYPE_ESTOP) {
        s_cancel_intentional = true;   /* operator ESTOP: suppress kind=3 */
        CommandParser_CancelMotion();
        s_pending_estop_action = cmd->estop_action;
        if (!CanGateway_SendEmergencyStop(cmd->estop_action)) return reject("CAN_TX_FAILED");
        return true;
    }
    if (cmd->type == CMD_TYPE_STOP) {
        clear_voice_motion();
        const bool cancel_distance = s_ctrl_state.motion_active;
        const uint8_t motion_sequence = s_ctrl_state.motion_sequence;
        s_ctrl_state.motion_active = false;
        s_ctrl_state.motion_status_seen = false;
        s_ctrl_state.is_holding_drive = false;
        s_ctrl_state.active_dir = DRIVE_DIR_STOP;
        s_ctrl_state.active_throttle = 0;
        if (CommandParser_HasControl(cmd->client_id))
            s_ctrl_state.direction_conflict_stop_required = false;
        CanGateway_CancelPendingCommands();
        if (cancel_distance) (void)CanGateway_SendMotionCancel(motion_sequence);
        if (!CanGateway_SendDriveCommand(0, 0, s_ctrl_state.active_steer)) {
            CommandParser_CancelMotion(); return reject("CAN_TX_FAILED");
        }
        return true;
    }
    if (cmd->type == CMD_TYPE_PING) {
        if (CommandParser_HasControl(cmd->client_id)) { s_ctrl_state.last_ping_time_ms = now; s_ctrl_state.last_client_activity_ms = now; }
        return true; // Keepalive is never a drive watchdog refresh.
    }
    if (cmd->type == CMD_TYPE_CLAIM_CONTROL) return claim_control_at(cmd->client_id, now) || reject("CONTROLLER_OWNED");
    if (!CommandParser_HasControl(cmd->client_id)) return reject("NOT_CONTROLLER");
    if (cmd->voice_session && elapsed_ms(now, s_ctrl_state.last_client_activity_ms) >= 350U) {
        CommandParser_RevokeController(cmd->client_id, CONTROLLER_REVOKE_CLIENT_TIMEOUT);
        return reject("CLIENT_TIMEOUT");
    }
    s_ctrl_state.last_client_activity_ms = now;
    if (cmd->type == CMD_TYPE_RELEASE_CONTROL) { CommandParser_ReleaseControl(cmd->client_id); return true; }
    if (cmd->type == CMD_TYPE_DISARM) { s_cancel_intentional = true; CommandParser_CancelMotion(); return true; }
    if (!CanGateway_IsConnected()) { CommandParser_CancelMotion(); return reject("CAN_DISCONNECTED"); }
    if (!CanGateway_IsTelemetryFresh()) { CommandParser_CancelMotion(); return reject("TELEMETRY_STALE"); }
    const TelemetryData_t& tel = CanGateway_GetTelemetry();
    if (!tel.system.vehicle_state_valid) return reject("STM32_PROTOCOL_UPGRADE_REQUIRED");
    if (cmd->type == CMD_TYPE_DISTANCE_RUN) {
        if (s_ctrl_state.voice_motion_active) {
            CommandParser_StopMotionKeepArmed();
            return reject("VOICE_OVERRIDE_STOPPED");
        }
        return execute_distance_run(cmd, now, tel);
    }
    if (cmd->type == CMD_TYPE_DISTANCE_UPDATE_SPEED) {
        return execute_distance_update_speed(cmd, now, tel);
    }
    if (cmd->type == CMD_TYPE_CLEAR_FAULT) {
        s_cancel_intentional = true;   /* operator CLEAR_FAULT: suppress kind=3 */
        CommandParser_CancelMotion();
        return CanGateway_SendClearFaultCommand() || reject("CAN_TX_FAILED");
    }
    if (cmd->type == CMD_TYPE_ARM) {
        if (s_ctrl_state.is_test_mode_safe) return reject("SAFE_MODE");
        if (s_pending_estop_action) return reject("ESTOP_PENDING");
        if (CanGateway_IsSTM32EStopped()) return reject("ESTOP_LATCHED");
        if (tel.system.fault_flags & (uint8_t)~0x02U) return reject("STM32_FAULT");
        if (!tel.odom.is_stationary) return reject("NOT_STATIONARY");
        if (s_ctrl_state.arm_pending) return reject("ARM_ALREADY_PENDING");
        if (tel.system.vehicle_state != 1U || tel.system.servo_state != 1U) return reject("STM32_NOT_DISARMED");
        s_ctrl_state.stop_required = false;
        s_ctrl_state.direction_conflict_stop_required = false;
        s_ctrl_state.sequence_initialized = false;
        CanGateway_CancelPendingCommands();
        if (!CanGateway_SendStop() || !CanGateway_SendArmCommand()) { CommandParser_CancelMotion(); return reject("CAN_TX_FAILED"); }
        s_status_error = "OK";
        s_session_can_epoch = CanGateway_GetFaultEpoch();
        s_ctrl_state.arm_pending = true;
        s_ctrl_state.armed_session = false;
        s_ctrl_state.arm_request_ms = now;
        s_ctrl_state.arm_baseline_counter = tel.system.rolling_counter;
        return true; // ACK=QUEUED; not armed until a new READY telemetry frame.
    }
    if (cmd->type == CMD_TYPE_DRIVE) {
        if (expire_voice_motion(millis())) return false;
        if (s_ctrl_state.is_test_mode_safe) return reject("SAFE_MODE");
        if (cmd->voice_session) {
            if (s_ctrl_state.voice_motion_active && cmd->speed_mode != s_voice_speed_mode)
                return reject("VELOCITY_MODE_STOP_FIRST");
            if (cmd->speed_mode == 1U) {
                const uint8_t flags = tel.odom.calib_status;
                const bool engineering = VelocityEngineering_Status(flags);
                const bool nominal = VelocityNominal_Status(flags);
                if (!tel.odom.is_fresh || (!engineering && !nominal && (flags & VELOCITY_READY_MASK) != VELOCITY_READY_MASK))
                    return reject("VELOCITY_NOT_CALIBRATED");
                const uint32_t limits = engineering ? VelocityEngineering_Limits((uint8_t)cmd->direction) :
                    VelocityEnvelope_Limits((uint8_t)cmd->direction);
                if (!VelocityEnvelope_Contains(limits, cmd->target_cmps))
                    return reject("VELOCITY_OUTSIDE_AUTHORIZED_ENVELOPE");
                if (engineering && (cmd->voice_deadline_ms != VELOCITY_ENGINEERING_MS ||
                    (!s_ctrl_state.voice_motion_active && (!tel.odom.is_stationary || !tel.drive.is_fresh || tel.drive.active_duty != 0U))))
                    return reject("VELOCITY_ENGINEERING_INTERLOCK");
            }
            if (!CMD_VOICE_COMMISSIONING_APPROVED || CMD_VOICE_PWM_LIMIT_PCT == 0U ||
                CMD_VOICE_PWM_LIMIT_PCT > CMD_THROTTLE_TEST_LIMIT_PCT)
                return reject("VOICE_COMMISSIONING_LOCKED");
            /* 0 = latched (no total-duration cap); non-zero = explicit bounded request. */
            if (cmd->voice_deadline_ms > CMD_VOICE_EXPLICIT_MAX_MS)
                return reject("VOICE_DEADLINE_INVALID");
            if (cmd->throttle_pct > CMD_THROTTLE_TEST_LIMIT_PCT)
                return reject("VOICE_PWM_LIMIT"); /* hardware ceiling; voice-specific 25% gate removed in v4 */
        }
        if (!s_ctrl_state.armed_session || s_ctrl_state.arm_pending || !CanGateway_IsSTM32Armed()) return reject("NOT_ARMED_READY");
        if (s_ctrl_state.motion_active) {
            if (cmd->direction == DRIVE_DIR_STOP && cmd->throttle_pct == 0U && !cmd->voice_session) {
                int16_t steer = cmd->steer_ddeg;
                if (steer < -350) steer = -350;
                else if (steer > 350) steer = 350;
                s_ctrl_state.active_steer = steer;
                const uint8_t next_counter = (uint8_t)(s_ctrl_state.motion_lease_counter + 1U);
                if (!CanGateway_SendMotionLease(s_ctrl_state.motion_sequence, next_counter, s_ctrl_state.active_steer))
                    return reject("MOTION_LEASE_TX_FAILED");
                s_ctrl_state.motion_lease_counter = next_counter;
                s_ctrl_state.motion_last_lease_ms = now;
                return true;
            }
            return reject("MOTION_TASK_ACTIVE_SEND_STOP_FIRST");
        }
        if (!cmd->has_sequence) return reject("SEQUENCE_REQUIRED");
        uint32_t delta = cmd->sequence_num - s_ctrl_state.last_sequence;
        if (s_ctrl_state.sequence_initialized && (delta == 0U || delta >= 0x80000000UL)) return reject("STALE_SEQUENCE");
        if (!cmd->voice_session && s_ctrl_state.voice_motion_active) {
            CommandParser_StopMotionKeepArmed();
            return reject("VOICE_OVERRIDE_STOPPED");
        }
        const bool requests_motion = cmd->direction == DRIVE_DIR_FORWARD || cmd->direction == DRIVE_DIR_REVERSE;
        if (cmd->voice_session) {
            if (s_session_can_epoch != CanGateway_GetFaultEpoch() || s_pending_estop_action ||
                CanGateway_IsSTM32EStopped() || (tel.system.fault_flags & (uint8_t)~0x02U)) {
                CommandParser_CancelMotion();
                return reject("VOICE_SAFETY_FAULT");
            }
            if ((!requests_motion && cmd->direction != DRIVE_DIR_STOP) ||
                (requests_motion ? cmd->throttle_pct == 0U : cmd->throttle_pct != 0U))
                return reject("VOICE_SETPOINT_INVALID");
            if (s_ctrl_state.voice_motion_active) {
                if (elapsed_ms(millis(), s_ctrl_state.last_command_time_ms) >= CMD_HOLD_TO_DRIVE_TIMEOUT_MS) {
                    stop_voice_burst_keep_session();   /* v5: motor stops, ARM + ownership kept */
                    return reject("DRIVE_TIMEOUT");
                }
                /* Group B: the steering target may change INSIDE a running session (same session id, direction and
                 * authorisation; the 150 ms refresh, ownership, deadline and fault checks above/below are unchanged).
                 * Only a start frame, another session, or a direction change is a mismatch. */
                if (cmd->voice_begin || cmd->voice_session_id != s_ctrl_state.last_voice_session_id ||
                    cmd->direction != s_ctrl_state.active_dir)
                    return reject("VOICE_SESSION_MISMATCH");
                if (cmd->steer_ddeg < -CMD_VOICE_STEER_MAX_DDEG || cmd->steer_ddeg > CMD_VOICE_STEER_MAX_DDEG)
                    return reject("VOICE_STEER_LIMIT");
            } else {
                const uint32_t id_delta = cmd->voice_session_id - s_ctrl_state.last_voice_session_id;
                if (!cmd->voice_begin || cmd->voice_session_id != cmd->sequence_num ||
                    (s_ctrl_state.voice_session_id_seen && (id_delta == 0U || id_delta >= 0x80000000UL)))
                    return reject("VOICE_NEW_CONFIRMATION_REQUIRED");
                if (s_ctrl_state.is_holding_drive) return reject("VOICE_STOP_REQUIRED");
                if (cmd->voice_deadline_ms != 0U && elapsed_ms(millis(), now) >= cmd->voice_deadline_ms)
                    return reject("VOICE_COMMAND_EXPIRED");
            }
        }
        if (requests_motion && s_ctrl_state.direction_conflict_stop_required)
            return reject("OPPOSITE_DIRECTION_STOP_REQUIRED");
        const bool current_motion = s_ctrl_state.is_holding_drive &&
            (s_ctrl_state.active_dir == DRIVE_DIR_FORWARD || s_ctrl_state.active_dir == DRIVE_DIR_REVERSE);
        if (requests_motion && current_motion && cmd->direction != s_ctrl_state.active_dir) {
            /* A second/opposite direction arriving before STOP is ambiguous.
             * Resolve it to STOP while retaining the explicit armed session. */
            s_ctrl_state.is_holding_drive = false;
            s_ctrl_state.active_dir = DRIVE_DIR_STOP;
            s_ctrl_state.active_throttle = 0;
            s_ctrl_state.direction_conflict_stop_required = true;
            CanGateway_CancelPendingCommands();
            if (!CanGateway_SendDriveCommand(DRIVE_DIR_STOP, 0, s_ctrl_state.active_steer)) {
                CommandParser_CancelMotion(); return reject("CAN_TX_FAILED");
            }
            return reject("OPPOSITE_DIRECTION_STOPPED");
        }
        uint8_t duty = cmd->throttle_pct > CMD_THROTTLE_TEST_LIMIT_PCT ? CMD_THROTTLE_TEST_LIMIT_PCT : cmd->throttle_pct;
        if (cmd->voice_session && cmd->voice_begin) {
            s_ctrl_state.voice_motion_active = true;
            s_voice_speed_mode = cmd->speed_mode;
            /* 0 => no absolute deadline (latched); 150 ms frame freshness is the live guard. */
            s_ctrl_state.voice_deadline_at_ms = cmd->voice_deadline_ms == 0U ? 0U : now + cmd->voice_deadline_ms;
            s_ctrl_state.voice_deadline_enabled = cmd->voice_deadline_ms != 0U;
            s_ctrl_state.last_voice_session_id = cmd->voice_session_id;
            s_ctrl_state.voice_session_id_seen = true;
        }
        if (expire_voice_motion(millis())) return false;
        if (!CanGateway_SendDriveCommandEx((uint8_t)cmd->direction, duty, cmd->steer_ddeg, cmd->speed_mode, cmd->target_cmps, cmd->speed_mode == 1U && cmd->voice_begin)) {
            CommandParser_CancelMotion(); return reject("CAN_TX_FAILED");
        }
        s_ctrl_state.sequence_initialized = true;
        s_ctrl_state.last_sequence = cmd->sequence_num;
        s_ctrl_state.last_command_time_ms = now;
        s_ctrl_state.active_dir = cmd->direction;
        s_ctrl_state.active_throttle = duty;
        s_ctrl_state.active_steer = cmd->steer_ddeg;
        s_ctrl_state.is_holding_drive = (cmd->direction == DRIVE_DIR_FORWARD || cmd->direction == DRIVE_DIR_REVERSE) && duty > 0;
        return true;
    }
    return reject("UNSUPPORTED_COMMAND");
}

void CommandParser_Process(uint32_t now)
{
    const TelemetryData_t& tel = CanGateway_GetTelemetry();
    if (s_ctrl_state.active_controller_id && elapsed_ms(now, s_ctrl_state.last_client_activity_ms) >= 350U) {
        s_status_error = "CLIENT_TIMEOUT";
        CommandParser_RevokeController(s_ctrl_state.active_controller_id, CONTROLLER_REVOKE_CLIENT_TIMEOUT);
    }
    if ((s_ctrl_state.arm_pending || s_ctrl_state.armed_session) && s_session_can_epoch != CanGateway_GetFaultEpoch()) {
        s_status_error = s_last_error = !CanGateway_IsConnected() ? "ARM_LOST_CAN_LINK" :
            !CanGateway_IsTelemetryFresh() ? "ARM_LOST_TELEMETRY_STALE" : "CAN_FAULT";
        CommandParser_CancelMotion();
    }
    if (s_ctrl_state.arm_pending) {
        if (!CanGateway_IsTelemetryFresh() || (tel.system.fault_flags & (uint8_t)~0x02U)) {
            s_last_error = !CanGateway_IsConnected() ? "CAN_DISCONNECTED" : !CanGateway_IsTelemetryFresh() ? "TELEMETRY_STALE" : "STM32_FAULT";
            s_status_error = s_last_error; CommandParser_CancelMotion();
        }
        else if (tel.system.rolling_counter != s_ctrl_state.arm_baseline_counter &&
                 (uint32_t)(tel.system.last_rx_tick_ms - s_ctrl_state.arm_request_ms) < 0x80000000UL &&
                 tel.system.vehicle_state == 2U && CanGateway_IsSTM32Armed()) {
            s_ctrl_state.arm_pending = false; s_ctrl_state.armed_session = true;
            record_arm_event(now, false, true, "ARM_CONFIRMED");
        } else if (elapsed_ms(now, s_ctrl_state.arm_request_ms) >= 1000U) {
            s_status_error = s_last_error = "ARM_ACK_TIMEOUT"; CommandParser_CancelMotion();
        }
    }
    if (s_ctrl_state.armed_session && !CanGateway_IsTelemetryFresh()) {
        s_status_error = s_last_error = "ARM_LOST_TELEMETRY_STALE";
        CommandParser_CancelMotion();
    } else if (s_ctrl_state.armed_session && !CanGateway_IsSTM32Armed()) {
        s_status_error = s_last_error = tel.system.is_fresh &&
            (tel.system.fault_flags & (uint8_t)~0x02U) ? "ARM_LOST_STM32_FAULT" :
            tel.system.is_fresh && tel.system.vehicle_state_valid && tel.system.vehicle_state == 1U ? "ARM_LOST_STM32_DISARMED" :
            "ARM_LOST_STM32_NOT_ARMED";
        CommandParser_CancelMotion();
    }
    if (s_ctrl_state.motion_active) {
        const bool safe_session = s_ctrl_state.active_controller_id != 0U &&
            s_ctrl_state.armed_session && !s_ctrl_state.arm_pending &&
            CanGateway_IsConnected() && CanGateway_IsTelemetryFresh() &&
            CanGateway_IsSTM32Armed() && !CanGateway_IsSTM32EStopped() &&
            (tel.system.fault_flags & (uint8_t)~0x02U) == 0U;
        if (!safe_session) {
            s_status_error = s_last_error = "MOTION_SESSION_LOST";
            CommandParser_CancelMotion();
        } else if (tel.motion.is_fresh &&
                   tel.motion.sequence == s_ctrl_state.motion_sequence) {
            s_ctrl_state.motion_status_seen = true;
            s_ctrl_state.motion_last_status_ms = tel.motion.last_rx_tick_ms;
            if (tel.motion.state == MOTION_STATUS_COMPLETED ||
                tel.motion.state == MOTION_STATUS_CANCELLED ||
                tel.motion.state == MOTION_STATUS_REJECTED) {
                /* Terminal task status is preserved for Dashboard telemetry. */
                s_ctrl_state.motion_active = false;
                s_ctrl_state.motion_status_seen = false;
                s_ctrl_state.motion_speed_mode = 0U;
                s_ctrl_state.motion_speed_or_duty = 0U;
                s_ctrl_state.is_holding_drive = false;
            } else if (tel.motion.state == MOTION_STATUS_FAULT) {
                s_status_error = s_last_error = motion_reason_name(tel.motion.reason);
                CommandParser_CancelMotion();
            }
        }

        if (s_ctrl_state.motion_active) {
            /* Once STM32 acknowledges (ACCEPTED or REJECTED) our pending speed_req_id on 0x204,
             * clear pending retransmission so ESP32 does not keep re-sending a rejected/handled update. */
            if (s_ctrl_state.motion_speed_mode != 0U &&
                tel.motion_speed.is_fresh &&
                tel.motion_speed.sequence == s_ctrl_state.motion_sequence &&
                tel.motion_speed.speed_req_id == s_ctrl_state.motion_speed_req_id) {
                s_ctrl_state.motion_speed_mode = 0U;
                s_ctrl_state.motion_speed_or_duty = 0U;
            }
            const uint32_t status_age = elapsed_ms(now, s_ctrl_state.motion_last_status_ms);
            const uint32_t initial_status_age = elapsed_ms(now, s_ctrl_state.motion_started_ms);
            if ((!s_ctrl_state.motion_status_seen && initial_status_age >= CAN_GW_MOTION_STATUS_TIMEOUT_MS) ||
                (s_ctrl_state.motion_status_seen && status_age >= CAN_GW_MOTION_STATUS_TIMEOUT_MS)) {
                s_status_error = s_last_error = "MOTION_STATUS_TIMEOUT";
                CommandParser_CancelMotion();
            } else if (elapsed_ms(now, s_ctrl_state.motion_last_lease_ms) >= CAN_GW_MOTION_LEASE_INTERVAL_MS) {
                if (elapsed_ms(now, s_ctrl_state.motion_last_lease_ms) >= 150U) {
                    s_status_error = s_last_error = "MOTION_LEASE_DEADLINE";
                    CommandParser_CancelMotion();
                } else {
                    const uint8_t next_counter = (uint8_t)(s_ctrl_state.motion_lease_counter + 1U);
                    if (!CanGateway_SendMotionLease(s_ctrl_state.motion_sequence, next_counter,
                                                    s_ctrl_state.active_steer,
                                                    s_ctrl_state.motion_speed_mode,
                                                    s_ctrl_state.motion_speed_or_duty,
                                                    s_ctrl_state.motion_speed_req_id)) {
                        s_status_error = s_last_error = "MOTION_LEASE_TX_FAILED";
                        CommandParser_CancelMotion();
                    } else {
                        s_ctrl_state.motion_lease_counter = next_counter;
                        s_ctrl_state.motion_last_lease_ms = now;
                    }
                }
            }
        }
    }
    (void)expire_voice_motion(now);
    if ((s_ctrl_state.is_holding_drive || s_ctrl_state.voice_motion_active) &&
        elapsed_ms(now, s_ctrl_state.last_command_time_ms) >= CMD_HOLD_TO_DRIVE_TIMEOUT_MS) {
        s_status_error = s_last_error = "DRIVE_TIMEOUT";
        FlightRecorder_Rec(FR_TMO, s_ctrl_state.voice_motion_active ? 1 : 0, 0, elapsed_ms(now, s_ctrl_state.last_command_time_ms), 0);
        FlightRecorder_Trigger(2);
        if (s_ctrl_state.voice_motion_active) {
            /* Group A v5: a late (>150 ms) voice frame stops the MOTOR (real refresh loss) but does NOT
             * disarm. ARM/ownership are genuine safety states and a scheduling hiccup on the WebView side
             * is not a DISARM condition. The next fresh voice command may drive again without re-ARM.
             * (Was gated on !is_holding_drive, which is always true while a voice session moves the car,
             * so this branch was dead and every refresh gap ended in CancelMotion -> DISARM.) */
            stop_voice_burst_keep_session();
        } else {
            CommandParser_CancelMotion();
        }
    }
    if (tel.system.is_fresh && CanGateway_IsSTM32EStopped()) s_pending_estop_action = 0;
    if (s_ctrl_state.stop_required && CanGateway_GetState() == CAN_GW_STATE_RUNNING) {
        if (!s_pending_estop_action && CanGateway_IsTelemetryFresh() && tel.system.vehicle_state_valid &&
            tel.system.vehicle_state == 1U && tel.system.servo_state == 1U) s_ctrl_state.stop_required = false;
        else if (elapsed_ms(now, s_ctrl_state.last_stop_attempt_ms) >= 50U) {
            s_ctrl_state.last_stop_attempt_ms = now;
            CanGateway_CancelPendingCommands();
            (void)CanGateway_SendStop(); (void)CanGateway_SendDisarmCommand();
            if (s_pending_estop_action) (void)CanGateway_SendEmergencyStop(s_pending_estop_action);
        }
    }
}

void CommandParser_OnClientDisconnect(uint32_t id)
{
    CommandParser_RevokeController(id, CONTROLLER_REVOKE_DISCONNECT);
}
void CommandParser_RevokeController(uint32_t id, ControllerRevokeReason_t reason)
{
    if (CommandParser_HasControl(id)) {
        if ((unsigned)reason < CONTROLLER_REVOKE_REASON_COUNT) s_controller_diagnostics.revoke_count[reason]++;
        FlightRecorder_Rec(FR_OWN, (uint8_t)reason, 0, id, 0);
        CommandParser_CancelMotion(); s_ctrl_state.active_controller_id = 0;
        s_ctrl_state.sequence_initialized = false;
    }
}
static bool claim_control_at(uint32_t id, uint32_t now)
{
    if (id == 0 || (s_ctrl_state.active_controller_id != 0 && s_ctrl_state.active_controller_id != id)) return false;
    if (s_ctrl_state.active_controller_id != id) {
        s_ctrl_state.motion_request_sequence_initialized = false;
        s_ctrl_state.last_motion_request_sequence = 0U;
    }
    if (s_ctrl_state.last_voice_owner_id != id) {
        s_ctrl_state.last_voice_owner_id = id;
        s_ctrl_state.voice_session_id_seen = false;
    }
    s_ctrl_state.active_controller_id = id;
    s_ctrl_state.last_client_activity_ms = now;
    s_status_error = "OK";
    s_last_error = "OK";
    return true; // Claiming never arms or changes actuator commands.
}
bool CommandParser_ClaimControl(uint32_t id) { return claim_control_at(id, millis()); }
void CommandParser_ReleaseControl(uint32_t id) { CommandParser_RevokeController(id, CONTROLLER_REVOKE_RELEASE); }
bool CommandParser_HasControl(uint32_t id) { return id != 0 && s_ctrl_state.active_controller_id == id; }
uint32_t CommandParser_GetControllerID(void) { return s_ctrl_state.active_controller_id; }
const ControllerState_t& CommandParser_GetState(void) { return s_ctrl_state; }

size_t CommandParser_FormatArmEventsJSON(char* buf, size_t len, uint32_t now)
{
    if (!buf || len < 64U) return 0U;
    uint32_t count = s_arm_event_seq < ARM_EVENT_LOG_CAP ? s_arm_event_seq : ARM_EVENT_LOG_CAP;
    uint32_t start = s_arm_event_seq > ARM_EVENT_LOG_CAP ? (s_arm_event_seq - ARM_EVENT_LOG_CAP) : 0U;
    int pos = snprintf(buf, len,
        "{\"uptime_ms\":%lu,\"boot_reason\":%d,\"armed\":%u,\"first_cause\":\"%s\",\"total\":%lu,\"events\":[",
        (unsigned long)now, (int)esp_reset_reason(),
        s_ctrl_state.armed_session ? 1U : 0U,
        s_arm_first_cause ? s_arm_first_cause : "NONE",
        (unsigned long)s_arm_event_seq);
    if (pos < 0 || (size_t)pos >= len) return 0U;
    for (uint32_t i = 0U; i < count; ++i) {
        const ArmEventRecord_t& e = s_arm_events[(start + i) % ARM_EVENT_LOG_CAP];
        int n = snprintf(buf + pos, len - (size_t)pos,
            "%s{\"seq\":%lu,\"t\":%lu,\"kind\":\"%s\",\"arm\":[%u,%u],\"first\":\"%s\",\"reason\":\"%s\","
            "\"veh\":%u,\"fault\":%u,\"m_act\":%u,\"m_seq\":%u,\"ages\":[%lu,%lu,%lu,%lu],\"ctrl\":%lu}",
            i ? "," : "", (unsigned long)e.seq, (unsigned long)e.timestamp_ms,
            e.is_first_cause ? "FIRST_CAUSE" : "FOLLOW_UP",
            (unsigned)e.prev_armed, (unsigned)e.new_armed,
            e.first_cause ? e.first_cause : "NONE", e.reason ? e.reason : "NONE",
            (unsigned)e.veh_state, (unsigned)e.fault_flags,
            (unsigned)e.motion_active, (unsigned)e.motion_seq,
            (unsigned long)e.drive_age_ms, (unsigned long)e.lease_age_ms,
            (unsigned long)e.client_age_ms, (unsigned long)e.tel_age_ms,
            (unsigned long)e.ctrl_id);
        if (n < 0 || (size_t)(pos + n) >= len - 4U) break;
        pos += n;
    }
    int tail = snprintf(buf + pos, len - (size_t)pos, "]}");
    if (tail < 0 || (size_t)(pos + tail) >= len) return 0U;
    return (size_t)(pos + tail);
}
void CommandParser_GetDiagnostics(ControllerDiagnostics_t* out) { if (out) *out = s_controller_diagnostics; }
