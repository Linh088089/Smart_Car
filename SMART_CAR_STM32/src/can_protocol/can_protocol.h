/**
  ******************************************************************************
  * @file    can_protocol.h
  * @brief   CAN Bus 2.0A Protocol & Telemetry Driver for STM32F446RE
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Hardware & Transceiver Configuration:
  * - Transceiver: SN65HVD230 (3.3V)
  * - STM32 Pins: PB8 (CAN1_RX), PB9 (CAN1_TX)
  * - Bitrate: 500 kbps (APB1 42MHz, Prescaler=6, BS1=11TQ, BS2=2TQ, SJW=1TQ)
  * - Mode: CAN_MODE_NORMAL
  *
  * Protocol Architecture (CAN 2.0A, 11-Bit Standard ID, Little-Endian):
  * - 0x050 : CMD_EMERGENCY_STOP  (ESP32 -> STM32, DLC=2)
  * - 0x100 : CMD_DRIVE           (ESP32 -> STM32, DLC=6)
  * - 0x102 : CMD_DISTANCE_RUN   (ESP32 -> STM32, DLC=8 sequence-tagged)
  * - 0x103 : CMD_DISTANCE_LEASE (ESP32 -> STM32, DLC=2)
  * - 0x104 : CMD_DISTANCE_CANCEL (ESP32 -> STM32, DLC=1)
  * - 0x105 : CMD_SYSTEM_CTRL     (ESP32 -> STM32, DLC=3)
  * - 0x110 : CMD_HEARTBEAT       (ESP32 -> STM32, DLC=2)
  * - 0x200 : TEL_DRIVE_STATUS    (STM32 -> ESP32, DLC=8, 20 Hz)
  * - 0x201 : TEL_ODOMETRY        (STM32 -> ESP32, DLC=8, 10 Hz)
  * - 0x202 : TEL_SYSTEM_STATUS   (STM32 -> ESP32, DLC=8, 10 Hz)
  * - 0x203 : TEL_DISTANCE_STATUS (STM32 -> ESP32, DLC=8)
  *
  * Functional Safety Notice:
  * In this module, received CAN frames update internal command caches and link
  * state flags only. They DO NOT directly actuate motor or servo outputs.
  *
  ******************************************************************************
  */

#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ========================================================================== */
/* CAN Protocol ID Dictionary                                                 */
/* ========================================================================== */
#define CAN_ID_CMD_EMERGENCY_STOP   0x050U  /*!< Highest priority emergency stop */
#define CAN_ID_CMD_DRIVE            0x100U  /*!< Speed, duty & steering command */
#define CAN_ID_CMD_DISTANCE         0x102U  /*!< Target distance run command */
#define CAN_ID_CMD_DISTANCE_LEASE   0x103U  /*!< Bounded motion-session lease */
#define CAN_ID_CMD_DISTANCE_CANCEL  0x104U  /*!< Cancel one distance task */
#define CAN_ID_CMD_SYSTEM           0x105U  /*!< Fault clear & system control */
#define CAN_ID_CMD_HEARTBEAT        0x110U  /*!< Gateway keep-alive frame */

#define CAN_ID_TEL_DRIVE_STATUS     0x200U  /*!< Dynamic velocity, RPM, angle, duty */
#define CAN_ID_TEL_ODOMETRY         0x201U  /*!< Integrated distance & stationary flag */
#define CAN_ID_TEL_SYSTEM_STATUS    0x202U  /*!< States, fault flags, battery, seq */
#define CAN_ID_TEL_DISTANCE_STATUS    0x203U  /*!< Distance task lifecycle/status */
#define CAN_ID_TEL_DISTANCE_SPEED_ACK 0x204U  /*!< Authoritative live distance speed-update ACK/REJECT */

/* Protocol Constants & Limits */
#define CAN_COMMAND_TIMEOUT_MS      200U    /*!< Watchdog timeout for drive commands */
#define CAN_HEARTBEAT_TIMEOUT_MS    500U    /*!< Connection loss timeout */
#define CAN_TEL_DRIVE_PERIOD_MS      50U    /*!< 20 Hz telemetry rate */
#define CAN_TEL_ODOM_PERIOD_MS      100U    /*!< 10 Hz telemetry rate */
#define CAN_TEL_SYSTEM_PERIOD_MS    100U    /*!< 10 Hz telemetry rate */

#define CAN_SECURITY_KEY_SYSTEM   0x55AAU   /*!< Magic key for system commands */

/* System Subcommand Codes */
#define SYS_CMD_CLEAR_FAULT         0x01U
#define SYS_CMD_SERVO_ENABLE        0x02U
#define SYS_CMD_SERVO_DISABLE       0x03U
#define SYS_CMD_STEER_CENTER        0x04U
#define SYS_CMD_ARM                 0x05U   /*!< Arm vehicle motion control */
#define SYS_CMD_DISARM              0x06U   /*!< Disarm vehicle to safe quiescent state */

#define CAN_BATT_VOLTAGE_UNMEASURED 0x0000U /*!< 0 mV indicates no physical ADC sensor installed */

/* Fault Bitmask Flags */
#define CAN_FAULT_FLAG_NONE         0x00U
#define CAN_FAULT_FLAG_ESTOP        (1U << 0)  /*!< Software emergency stop active */
#define CAN_FAULT_FLAG_CMD_TIMEOUT  (1U << 1)  /*!< Drive command timeout > 200 ms */
#define CAN_FAULT_FLAG_BUS_ERROR    (1U << 2)  /*!< Physical CAN bus error / Bus-off */
#define CAN_FAULT_FLAG_RX_OVERRUN   (1U << 3)  /*!< Hardware FIFO overrun detected */
#define CAN_FAULT_FLAG_MOTOR_ERROR  (1U << 4)  /*!< Motor module in fault state */
#define CAN_FAULT_FLAG_SERVO_ERROR  (1U << 5)  /*!< Servo module in fault state */

/**
  * @brief CAN Link Connection States
  */
typedef enum {
    CAN_LINK_DISCONNECTED = 0,  /*!< Boot / Waiting for first valid frame */
    CAN_LINK_CONNECTED,         /*!< Communication active and fresh */
    CAN_LINK_TIMEOUT,           /*!< No inbound CAN activity for > CAN_HEARTBEAT_TIMEOUT_MS */
    CAN_LINK_BUS_OFF            /*!< Hardware bus-off detected by bxCAN */
} CAN_LinkState_t;

typedef struct {
    uint32_t heartbeat_rx_count;
    uint32_t last_heartbeat_tick_ms;
    uint32_t heartbeat_age_ms;
    uint32_t rx_activity_count;
    uint32_t last_rx_activity_tick_ms;
    uint32_t rx_activity_age_ms;
    uint32_t rx_error_count;
    uint32_t rx_overrun_count;
    uint32_t drive_command_age_ms;   /*!< valid only when drive_command_valid != 0 (else UINT32_MAX) */
    uint8_t  drive_command_valid;    /*!< a DRIVE has been accepted since last Init/Invalidate */
    uint32_t disarm_command_rx_count;
    uint32_t bus_off_count;
    uint32_t error_callback_count;
    uint32_t telemetry_tx_attempt_count;
    uint32_t telemetry_tx_success_count;
    uint32_t telemetry_tx_failure_count;
    uint32_t first_rx_tick_ms;
    uint32_t first_telemetry_tx_tick_ms;
    uint32_t can_esr;
    uint32_t hal_error_code;
    /* First event that asserted CAN_FAULT_FLAG_BUS_ERROR since protocol init. */
    uint32_t first_bus_fault_tick_ms;
    uint32_t first_bus_fault_hal_error;
    uint32_t first_bus_fault_esr;
    uint32_t bus_fault_event_count;
    uint32_t last_bus_fault_tick_ms;
    uint32_t last_bus_fault_hal_error;
    uint32_t last_bus_fault_esr;
    uint32_t last_bus_fault_tx_id;
    uint32_t first_rx_std_id;
    uint32_t first_telemetry_tx_std_id;
    uint32_t can_notification_status;
    uint32_t can_start_status;
    uint8_t first_bus_fault_reason;
    uint8_t first_bus_fault_seen;
    uint32_t first_bus_fault_tx_id;
    uint8_t last_bus_fault_reason;
    uint8_t link_state;
    uint8_t protocol_fault_flags;
    uint8_t safety_fault_flags;
    uint8_t published_fault_flags;
    uint8_t heartbeat_seen;
    uint8_t bus_error_latched;
} CAN_ProtocolDiagnostics_t;

typedef enum {
    CAN_BUS_FAULT_NONE = 0,
    CAN_BUS_FAULT_TX_MAILBOX_FULL,
    CAN_BUS_FAULT_TX_ADD_FAILED,
    CAN_BUS_FAULT_FILTER_CONFIG,
    CAN_BUS_FAULT_NOTIFICATION_START,
    CAN_BUS_FAULT_HAL_START,
    CAN_BUS_FAULT_BUS_OFF,
    CAN_BUS_FAULT_HAL_CALLBACK
} CAN_BusFaultReason_t;

/**
  * @brief Return Status Codes
  */
typedef enum {
    CAN_STATUS_OK = 0,
    CAN_STATUS_ERROR,
    CAN_STATUS_TIMEOUT,
    CAN_STATUS_INVALID_PARAM,
    CAN_STATUS_MAILBOX_FULL
} CAN_Status_t;

/* ========================================================================== */
/* Inbound Command Payloads                                                   */
/* ========================================================================== */

/**
  * @brief Parsed CMD_DRIVE (0x100) structure
  */
typedef struct {
    uint8_t  direction;         /*!< 0: STOP, 1: FORWARD, 2: REVERSE, 3: BRAKE */
    uint8_t  speed_duty;        /*!< Commanded duty cycle (0..100%) */
    int16_t  steer_angle_ddeg;  /*!< Commanded angle in 0.1 deg (-450..+450) */
    uint8_t  sequence_num;      /*!< Rolling frame sequence number */
    bool     bench_begin;       /*!< One-shot app bench start; refresh frames never grant a start */
    bool     velocity_v2;       /*!< Canonical velocity mode decoded from negotiated mode 3 */
    bool     velocity_begin;    /*!< Set only on mode 3 start frame */
    uint32_t rx_timestamp_ms;   /*!< SysTick arrival timestamp */
    bool     is_fresh;          /*!< Freshness flag (< 200 ms old) */
    uint8_t  speed_mode;        /*!< 0: PWM open-loop (duty), 1: VELOCITY closed-loop (Group C) */
    uint16_t target_cmps;       /*!< VELOCITY mode: target speed in integer cm/s; 0 in PWM mode */
} CAN_DriveCommand_t;

/** CMD_DRIVE (0x100) wire format.
 *  DLC=6 (legacy, unchanged): [0]=dir [1]=duty% [2..3]=steer ddeg LE [4]=seq [5]=0x00 reserved. Always PWM mode.
 *  DLC=8 (Group C):           [0..5] as above, [6]=mode (0 PWM, 1 VELOCITY), [7]=target cm/s (VELOCITY) or 0 (PWM).
 *  In VELOCITY mode [1] (duty) carries the ESP32-validated duty CEILING (1..100, still clamped by Motor max duty);
 *  the STM32 regulates duty <= that ceiling from encoder feedback. A DLC=8 frame with an unknown mode, or a VELOCITY
 *  frame with cm/s outside 5..100, or a PWM frame with [7]!=0, is rejected (does not refresh the watchdog).
 *  Firmware older than this release only accepts DLC=6 and therefore DROPS DLC=8 frames: a velocity target can never be
 *  misread as a PWM duty by old firmware (and STM32 telemetry 0x201 byte7 bit1 tells the ESP32 the feature exists). */
#define CAN_DRIVE_MODE_PWM        0U
#define CAN_DRIVE_MODE_VELOCITY   1U
#define CAN_DRIVE_MODE_APP_BENCH  2U
#define CAN_TEL_CAP_APP_BENCH     0x20U
#define CAN_TEL_CAP_BENCH_BEGIN   0x40U
#define CAN_DRIVE_BENCH_BEGIN    0x01U
#define CAN_DRIVE_VEL_MIN_CMPS    5U
#define CAN_DRIVE_VEL_MAX_CMPS    100U
#define CAN_TEL_VEL_RUNNING       0x08U   /*!< 0x201 byte7 bit3: velocity regulator RUNNING */
#define CAN_TEL_VEL_INHIBITED     0x10U   /*!< 0x201 byte7 bit4: velocity regulator INHIBITED (latched until STOP/reset) */
#define CAN_TEL_CAP_VELOCITY_READY 0x04U  /*!< 0x201 byte7 bit2: velocity regulator calibrated+enabled (targets accepted) */
#define CAN_TEL_CAP_VELOCITY_MODE 0x02U   /*!< 0x201 byte7 bit1: VELOCITY mode supported (bit0 = encoder calibrated) */

#define CAN_DISTANCE_MODE_VELOCITY 0U     /*!< 0x102 closed-loop PI velocity + distance */
#define CAN_DISTANCE_MODE_PWM      1U     /*!< 0x102 configured PWM + distance */
#define CAN_DISTANCE_DIR_PWM_FLAG  0x80U  /*!< 0x102 byte6 bit7: 1 = PWM mode, 0 = VELOCITY mode */

/**
  * @brief Parsed CMD_DISTANCE_RUN (0x102); DLC 7 is legacy and non-executable.
  */
typedef struct {
    int32_t  distance_mm;       /*!< Target distance in mm */
    int16_t  cruise_speed_mms;  /*!< Target speed in mm/s (VELOCITY mode) */
    uint8_t  target_duty_pct;   /*!< Target duty in % (PWM mode) */
    uint8_t  control_mode;      /*!< CAN_DISTANCE_MODE_VELOCITY or CAN_DISTANCE_MODE_PWM */
    uint8_t  direction;         /*!< 1: FORWARD, 2: REVERSE */
    uint8_t  sequence_num;      /*!< Motion task sequence; required by executor */
    bool     has_sequence;
    uint32_t rx_timestamp_ms;
    bool     is_fresh;
} CAN_DistanceCommand_t;

#define CAN_LEASE_SPEED_NONE     0U
#define CAN_LEASE_SPEED_PWM      1U
#define CAN_LEASE_SPEED_VELOCITY 2U

#define CAN_SPEED_ACK_BASELINE   0U
#define CAN_SPEED_ACK_ACCEPTED   1U
#define CAN_SPEED_ACK_REJECTED   2U
#define CAN_SPEED_ACK_CUTOFF_BIT 0x04U

typedef struct {
    uint8_t command_sequence;
    uint8_t lease_counter;
    int16_t steer_ddeg;
    bool has_steer;
    uint8_t speed_mode;       /*!< CAN_LEASE_SPEED_NONE / PWM / VELOCITY */
    uint16_t speed_or_duty;   /*!< 10..100 (%) in PWM mode, 70..900 (mm/s) in VELOCITY mode */
    uint8_t speed_req_id;     /*!< 1..255 request correlation ID (0 = none) */
    bool has_speed_update;
    uint32_t rx_timestamp_ms;
    bool is_fresh;
} CAN_DistanceLease_t;

typedef struct {
    uint8_t command_sequence;
    uint32_t rx_timestamp_ms;
    bool is_fresh;
} CAN_DistanceCancel_t;

typedef enum {
    CAN_DISTANCE_STATUS_IDLE = 0,
    CAN_DISTANCE_STATUS_ACCEPTED,
    CAN_DISTANCE_STATUS_RUNNING,
    CAN_DISTANCE_STATUS_COMPLETED,
    CAN_DISTANCE_STATUS_CANCELLED,
    CAN_DISTANCE_STATUS_FAULT,
    CAN_DISTANCE_STATUS_REJECTED
} CAN_DistanceStatusState_t;

/**
  * @brief Parsed CMD_EMERGENCY_STOP (0x050) structure
  */
typedef struct {
    uint8_t  action_code;       /*!< 0x01: Coast, 0x02: Active Brake, 0xFF: Hard Halt */
    uint8_t  sequence_num;
    uint32_t rx_timestamp_ms;
    bool     is_active;
} CAN_EStopCommand_t;

/* ========================================================================== */
/* Public Control & Diagnostics API                                           */
/* ========================================================================== */

/**
  * @brief  Initialize CAN1 filter banks, state machines, and clear command caches.
  * @retval CAN_STATUS_OK on success.
  */
CAN_Status_t CAN_Protocol_Init(void);

/**
  * @brief  Activate CAN1 notifications (RX FIFO0, Error, Bus-off) and start bxCAN.
  * @retval CAN_STATUS_OK on success, CAN_STATUS_ERROR otherwise.
  */
CAN_Status_t CAN_Protocol_Start(void);

/**
  * @brief  Periodic background process function.
  *         Monitors command watchdog timeouts, evaluates bus health, and dispatches
  *         telemetry frames at their scheduled intervals.
  * @param  current_tick_ms Current system timestamp (e.g. from HAL_GetTick()).
  * @retval CAN_STATUS_OK.
  */
CAN_Status_t CAN_Protocol_Process(uint32_t current_tick_ms);

/**
  * @brief  Gather sensor & actuator feedback from Motor, Encoder, and Servo modules
  *         and transmit telemetry frames over CAN1 if mailboxes are free.
  * @param  current_tick_ms Current system timestamp in ms.
  * @retval CAN_STATUS_OK on success, or CAN_STATUS_MAILBOX_FULL if congested.
  */
CAN_Status_t CAN_Protocol_SendTelemetry(uint32_t current_tick_ms);

/**
  * @brief  Query current CAN link connection state.
  * @retval CAN_LinkState_t.
  */
CAN_LinkState_t CAN_Protocol_GetLinkState(void);

/**
  * @brief  Check if the latest drive command is fresh (received within 200 ms).
  * @retval true if fresh and link is connected, false otherwise.
  */
bool CAN_Protocol_IsCommandFresh(void);
/* Drop cached setpoint at every ARM/DISARM boundary; never replay it. */
void CAN_Protocol_InvalidateDriveCommand(void);

/**
  * @brief  Retrieve a copy of the latest validated drive command.
  * @param  out_cmd Pointer to output structure.
  * @retval CAN_STATUS_OK on success, CAN_STATUS_INVALID_PARAM if out_cmd is NULL.
  */
CAN_Status_t CAN_Protocol_GetLatestCommand(CAN_DriveCommand_t *out_cmd);

/**
  * @brief  Retrieve a copy of the emergency stop state.
  * @param  out_estop Pointer to output structure.
  * @retval CAN_STATUS_OK on success.
  */
CAN_Status_t CAN_Protocol_GetEStopStatus(CAN_EStopCommand_t *out_estop);

/**
  * @brief  Retrieve active communication fault bitmask flags.
  * @retval uint8_t bitmask (see CAN_FAULT_FLAG_*).
  */
uint8_t CAN_Protocol_GetFaultFlags(void);
void CAN_Protocol_GetDiagnostics(uint32_t now_ms, CAN_ProtocolDiagnostics_t *out);
uint8_t CAN_Protocol_GetPublishedFaultFlags(void);

/**
  * @brief  Request fault flags clearance (only allowed if security key was valid).
  */
void CAN_Protocol_ClearFaultFlags(void);

/**
  * @brief  Query and clear arm / disarm / clear-fault request flags set by CAN.
  */
bool CAN_Protocol_IsArmRequested(void);
void CAN_Protocol_ClearArmRequest(void);
bool CAN_Protocol_IsDisarmRequested(void);
void CAN_Protocol_ClearDisarmRequest(void);
bool CAN_Protocol_IsClearFaultRequested(void);
void CAN_Protocol_ClearFaultRequest(void);
void CAN_Protocol_ClearEStop(void);

/**
  * @brief  Distance run command query & clear API.
  */
bool CAN_Protocol_IsDistanceCommandFresh(void);
void CAN_Protocol_ClearDistanceCommand(void);
bool CAN_Protocol_TakeDistanceCommand(CAN_DistanceCommand_t *out_command);
void CAN_Protocol_GetDistanceLease(CAN_DistanceLease_t *out_lease);
bool CAN_Protocol_TakeDistanceCancel(CAN_DistanceCancel_t *out_cancel);
CAN_Status_t CAN_Protocol_SendDistanceStatus(uint8_t command_sequence,
                                             CAN_DistanceStatusState_t state,
                                             uint8_t reason,
                                             uint16_t progress_permille,
                                             int16_t measured_speed_mms);
CAN_Status_t CAN_Protocol_SendDistanceSpeedAck(uint8_t command_sequence,
                                               uint8_t speed_req_id,
                                               uint8_t result,
                                               bool cutoff_latched,
                                               uint8_t reject_reason,
                                               uint8_t active_mode,
                                               uint16_t active_target);


/* ---- P0-A forensic instrumentation (observe-only; no motion/safety decision depends on it) ---- */
#define CAN_DRV_REJ_RING 8U
typedef enum { CAN_DRV_REJ_NONE=0, CAN_DRV_REJ_DLC, CAN_DRV_REJ_PAYLOAD, CAN_DRV_REJ_MODE_EXT,
               CAN_DRV_REJ_SEQ_DUP, CAN_DRV_REJ_SEQ_STALE } CAN_DrvRejReason_t;
typedef struct { uint32_t tick_ms, since_acc_ms; uint8_t seq, rx_seq, delta, dir, dlc, mode, reason, init; } CAN_DrvRejEvent_t;
typedef struct {
    uint32_t rx_total, dlc6, dlc8, acc_move, acc_stop;
    uint32_t rej_dlc, rej_payload, rej_mode_ext, rej_seq_dup, rej_seq_stale;
    uint32_t last_rx_tick, last_acc_tick, last_stop_tick, rej_total;
    uint8_t  last_rx_seq, last_acc_seq, rx_seq, rx_seq_init, ring_head, ring_count;
    uint32_t future_ts_events;     /*!< legacy: watchdog evaluated with last_cmd_tick > loop tick (negative age) */
    uint32_t legacy_race_prevented;/*!< observational: old loop-tick watchdog would have produced a false timeout */
    uint32_t race_loop_tick, race_wd_tick, race_last_cmd_tick, race_legacy_age, race_corrected_age; /*!< last prevented-race sample */
    uint32_t wd_max_cs_us_x1;      /*!< reserved */
    CAN_DrvRejEvent_t ring[CAN_DRV_REJ_RING];
} CAN_DriveForensics_t;
typedef struct {
    uint8_t  frozen, source, signed_age_negative, protocol_faults, safety_faults, link_state, vehicle_state, rx_seq, rx_seq_init, safety_seq, safety_seq_init, is_fresh, armed;
    uint32_t loop_tick_ms, fresh_tick_ms, last_cmd_tick_ms, raw_age_ms, drive_rx_tick_ms, last_rx_tick_ms, heartbeat_tick_ms;
    uint32_t rx_overrun, rx_error, rej_total, rx_total, acc_total;
    int32_t  signed_age_ms;
    uint32_t later_timeouts;
} CAN_TimeoutSnapshot_t;
void CAN_Protocol_GetDriveForensics(CAN_DriveForensics_t *out);
#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
uint32_t CAN_Protocol_GetAcceptedStopCount(void);
#endif
void CAN_Protocol_FreezeTimeoutEvidence(uint32_t loop_tick_ms);       /* observe-only; call BEFORE Vehicle_Disarm */
bool CAN_Protocol_GetTimeoutSnapshot(CAN_TimeoutSnapshot_t *out);   /* true when a snapshot is frozen; persists across Disarm/Invalidate */
bool CAN_Protocol_IsPeerEverConnected(void);                        /* true after first valid CAN RX frame since boot */
CAN_Status_t CAN_Protocol_ReinitAndStart(void);                     /* bounded DISARMED-only bxCAN recovery */

#ifdef __cplusplus
}
#endif

#endif /* CAN_PROTOCOL_H */

