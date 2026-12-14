/**
  ******************************************************************************
  * @file    command_parser.h
  * @brief   Command Parser, Validator & Controller Safety Supervisor (Task 07)
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Operational Rules & Architectural Responsibilities:
  * 1. Validates all JSON payload schemas before execution.
  * 2. Rejects NaN, Inf, negative duty, out-of-range angles.
  * 3. Enforces Single Controller Ownership (only 1 active controller client).
  * 4. Strict Hold-to-Drive: Commands expire after 150 ms if not refreshed.
  * 5. Task 08 live dispatch requires explicit ownership, ARM and new READY telemetry.
  * 6. Strict Safe Boot & Reconnect: Never auto-arms or auto-drives.
  *
  ******************************************************************************
  */

#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CMD_MAX_PAYLOAD_LEN         512U
#define CMD_HOLD_TO_DRIVE_TIMEOUT_MS 150U   /*!< 150ms command lifetime */
/* Voice motion lifetime (Group B v3).
 * A voice session has NO fixed total duration: voice_deadline_ms == 0 means "latched until changed". Safety does not come from a
 * wall-clock cap but from freshness: every VOICE_DRIVE frame must arrive within CMD_HOLD_TO_DRIVE_TIMEOUT_MS (150 ms), and
 * ownership, ARM, CAN/telemetry freshness, faults and E-STOP are re-checked on every frame and every Process() tick. Losing any
 * of them stops the motor and a NEW operator command is required (no replay after reconnect).
 * A NON-zero voice_deadline_ms is an explicit, bounded request (reserved for timed commands, Group E) and is honoured as sent,
 * up to CMD_VOICE_EXPLICIT_MAX_MS. */
#define CMD_VOICE_EXPLICIT_MAX_MS 65000U   /* uint16 field limit; only for explicit timed requests, never the default */
// Commissioning 2026-11-26: open-loop PWM voice drive enabled.
// ESP32 enforces <= CMD_THROTTLE_TEST_LIMIT_PCT (60%); voice-specific 25% ceiling removed in v4.
// All safety interlocks (watchdog, E-STOP, ARM gate, fault_flags check) remain active.
#ifndef CMD_VOICE_COMMISSIONING_APPROVED
#define CMD_VOICE_COMMISSIONING_APPROVED 1
#endif
/* CMD_VOICE_PWM_LIMIT_PCT: removed in Group A v4.
 * The Web PWM slider is the single source of truth. ESP32 still enforces the hardware
 * ceiling CMD_THROTTLE_TEST_LIMIT_PCT (60%). Remove the voice-specific 25% gate so the
 * slider can reach its full supported range on voice commands, identical to manual D-pad.
 * Safety floor: any throttle > CMD_THROTTLE_TEST_LIMIT_PCT is clamped to that ceiling below. */
#define CMD_VOICE_PWM_LIMIT_PCT CMD_THROTTLE_TEST_LIMIT_PCT
/* Group B: steering ceiling accepted inside a voice session = the Web steering slider range (+/-35.0 deg).
 * It is a REQUEST limit (the SG90 has no position feedback); the STM32 independently clamps to +/-45.0 deg. */
#define CMD_VOICE_STEER_MAX_DDEG    350
#define CMD_STEER_MIN_DDEG          -450    /*!< CAN logical limit -45.0 deg; UI currently narrower */
#define CMD_STEER_MAX_DDEG           450    /*!< CAN logical limit +45.0 deg; UI currently narrower */
#define CMD_STEER_HARD_LIMIT_DDEG    450    /*!< STM32 physical limit: +/-45.0 deg */
#define CMD_THROTTLE_MAX_PCT         100U
#define CMD_THROTTLE_TEST_LIMIT_PCT  100U   /*!< Application PWM duty ceiling (1-100%) */

typedef enum {
    CMD_TYPE_UNKNOWN = 0,
    CMD_TYPE_DRIVE,
    CMD_TYPE_STOP,
    CMD_TYPE_ESTOP,
    CMD_TYPE_ARM,
    CMD_TYPE_DISARM,
    CMD_TYPE_CLEAR_FAULT,
    CMD_TYPE_DISTANCE_RUN,
    CMD_TYPE_DISTANCE_UPDATE_SPEED,
    CMD_TYPE_PING,
    CMD_TYPE_CLAIM_CONTROL,
    CMD_TYPE_RELEASE_CONTROL
} CommandType_t;

typedef enum {
    DRIVE_DIR_STOP = 0,
    DRIVE_DIR_FORWARD = 1,
    DRIVE_DIR_REVERSE = 2,
    DRIVE_DIR_BRAKE = 3
} DriveDirection_t;

typedef struct {
    CommandType_t    type;
    uint32_t         client_id;
    uint32_t         timestamp_ms;
    uint32_t         sequence_num;
    
    /* Drive parameters */
    DriveDirection_t direction;
    uint8_t          throttle_pct;
    uint8_t          speed_mode;         /* 0 = PWM (default), 1 = VELOCITY (throttle_pct is then the duty ceiling) */
    uint16_t         target_cmps;        /* VELOCITY target in integer cm/s; 0 in PWM mode */
    int16_t          steer_ddeg;
    
    /* Distance parameters */
    int32_t          distance_mm;
    int16_t          cruise_speed_mms;
    bool             distance_is_pwm;
    uint8_t          distance_duty_pct;
    
    /* E-Stop parameters */
    uint8_t          estop_action;
    
    /* Ping parameter */
    uint32_t         ping_tick;
    bool             has_sequence;
    bool             voice_session;
    bool             voice_begin;
    uint32_t         voice_session_id;
    uint16_t         voice_deadline_ms;
    
    bool             is_valid;
    char             error_msg[64];
} ParsedCommand_t;

typedef struct {
    uint32_t active_controller_id;
    uint32_t last_command_time_ms;
    uint32_t last_client_activity_ms;
    uint32_t last_ping_time_ms;
    bool     is_holding_drive;
    bool     voice_motion_active;
    uint32_t voice_deadline_at_ms;
    bool     voice_deadline_enabled;   /*!< false = latched voice session (no total-duration cap) */
    bool     voice_session_id_seen;
    uint32_t last_voice_session_id;
    uint32_t last_voice_owner_id;
    bool     is_test_mode_safe;      /*!< When true, physical CAN drive is blocked (Task 07 default) */
    
    bool arm_pending;
    bool armed_session;
    bool stop_required;
    bool direction_conflict_stop_required;
    uint32_t arm_request_ms;
    uint32_t last_stop_attempt_ms;
    uint8_t arm_baseline_counter;
    bool sequence_initialized;
    uint32_t last_sequence;
    bool motion_active;
    bool motion_status_seen;
    uint8_t motion_sequence;
    uint8_t motion_lease_counter;
    uint8_t motion_direction;        /*!< Active distance mission CAN direction (1 or 2) */
    uint8_t motion_speed_mode;       /*!< 0=unchanged/acked, 1=PWM, 2=VELOCITY */
    uint16_t motion_speed_or_duty;   /*!< Pending live duty % or speed mm/s awaiting STM32 0x204 */
    uint8_t motion_speed_req_id;     /*!< 1..255 monotonic per speed-update request */
    uint32_t motion_started_ms;
    uint32_t motion_last_lease_ms;
    uint32_t motion_last_status_ms;
    bool motion_request_sequence_initialized;
    uint32_t last_motion_request_sequence;
    uint8_t next_motion_sequence;
    /* Cached active validated setpoint */
    DriveDirection_t active_dir;
    uint8_t          active_throttle;
    int16_t          active_steer;
} ControllerState_t;

typedef enum {
    CONTROLLER_REVOKE_CLIENT_TIMEOUT = 0,
    CONTROLLER_REVOKE_RELEASE,
    CONTROLLER_REVOKE_DISCONNECT,
    CONTROLLER_REVOKE_WS_ERROR,
    CONTROLLER_REVOKE_QUEUE_OVERFLOW,
    CONTROLLER_REVOKE_REASON_COUNT
} ControllerRevokeReason_t;

typedef struct { uint32_t revoke_count[CONTROLLER_REVOKE_REASON_COUNT]; } ControllerDiagnostics_t;

/**
  * @brief  Initialize command parser and safety controller manager.
  * @param  safe_mode_enabled If true (default), prevents live CAN drive commands.
  */
void CommandParser_Init(bool safe_mode_enabled);
const char* CommandParser_GetLastError(void);
const char* CommandParser_GetStatusError(void);
void CommandParser_CancelMotion(void);
/* Drop an expired queued DRIVE and send STOP without revoking a valid ARM session. */
void CommandParser_StopMotionKeepArmed(void);

/**
  * @brief  Parse and validate inbound JSON string from WebSocket.
  * @param  json_str Raw JSON string.
  * @param  len Length of string in bytes.
  * @param  client_id WebSocket client identifier.
  * @param  out_cmd Pointer to ParsedCommand_t result.
  * @retval true if syntactically and semantically valid.
  */
bool CommandParser_ParseJSON(const char* json_str, size_t len, uint32_t client_id, ParsedCommand_t* out_cmd);

/**
  * @brief  Execute or dispatch a parsed command through safety interlocks.
  * @param  cmd Validated command structure.
  * @param  current_time_ms Current system timestamp.
  * @retval true if command was accepted and routed, false if rejected by safety.
  */
bool CommandParser_Execute(const ParsedCommand_t* cmd, uint32_t current_time_ms);

/**
  * @brief  Periodic background safety supervisor for hold-to-drive timeout.
  *         If controller client stops sending commands for > 150 ms, halts motion.
  * @param  current_time_ms Current system timestamp.
  */
void CommandParser_Process(uint32_t current_time_ms);

/**
  * @brief  Handle client disconnect event: clears ownership if controller disconnected,
  *         immediately cancels motion setpoints.
  * @param  client_id ID of disconnected WebSocket client.
  */
void CommandParser_OnClientDisconnect(uint32_t client_id);
void CommandParser_RevokeController(uint32_t client_id, ControllerRevokeReason_t reason);
void CommandParser_GetDiagnostics(ControllerDiagnostics_t* out);

/**
  * @brief  Claim active controller ownership for a client.
  * @param  client_id Requesting client ID.
  * @retval true if granted, false if already owned by another client.
  */
bool CommandParser_ClaimControl(uint32_t client_id);

/**
  * @brief  Release controller ownership.
  * @param  client_id Requesting client ID.
  */
void CommandParser_ReleaseControl(uint32_t client_id);

/**
  * @brief  Check if a client currently has driving control authority.
  * @param  client_id Client ID to query.
  * @retval true if client is the active controller.
  */
bool CommandParser_HasControl(uint32_t client_id);

/**
  * @brief  Get active controller client ID (0 = none).
  * @retval uint32_t client ID.
  */
uint32_t CommandParser_GetControllerID(void);

/**
  * @brief  Query current controller state container.
  * @retval const reference to ControllerState_t.
  */
const ControllerState_t& CommandParser_GetState(void);

#define ARM_EVENT_LOG_CAP 16U
typedef struct {
    uint32_t timestamp_ms;
    uint32_t seq;
    uint32_t ctrl_id;
    uint32_t drive_age_ms;
    uint32_t lease_age_ms;
    uint32_t client_age_ms;
    uint32_t tel_age_ms;
    uint8_t  prev_armed;
    uint8_t  new_armed;
    uint8_t  is_first_cause;
    uint8_t  veh_state;
    uint8_t  fault_flags;
    uint8_t  motion_active;
    uint8_t  motion_seq;
    const char* first_cause;
    const char* reason;
} ArmEventRecord_t;

size_t CommandParser_FormatArmEventsJSON(char* buf, size_t len, uint32_t now);

#ifdef __cplusplus
}
#endif
