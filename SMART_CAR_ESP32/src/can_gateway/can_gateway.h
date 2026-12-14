/**
  ******************************************************************************
  * @file    can_gateway.h
  * @brief   ESP32 TWAI (CAN Bus) Gateway Driver for Smart Car Project DOAN2
  *          Coordinates bi-directional 500 kbps CAN communication with STM32.
  ******************************************************************************
  * @attention
  *
  * Hardware Pinout & Architecture:
  * - ESP32 Board: DOIT ESP32 DEVKIT V1 (ESP-WROOM-32)
  * - Transceiver: SN65HVD230 (3.3V Logic)
  * - GPIO16 -> TWAI_TX -> SN65HVD230 CTX
  * - GPIO17 -> TWAI_RX <- SN65HVD230 CRX
  * - Bitrate: 500 kbps (TWAI_TIMING_CONFIG_500KBITS())
  * - Protocol: CAN 2.0A Classic (Standard 11-Bit Identifier, Little-Endian)
  *
  * Strict Safety Policies:
  * 1. Cold boot or reconnect NEVER automatically commands motion or ARM.
  * 2. Heartbeat (0x110) transmitted periodically every 100 ms with rolling 8-bit seq.
  * 3. Telemetry decoded into strongly-typed structures with freshness timestamps.
  * 4. Automatic hardware bus-off detection, recovery initiation, and fault reporting.
  * 5. Honest Telemetry: 0 mV indicates unmeasured battery, not empty battery.
  *
  ******************************************************************************
  */

#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stdbool.h>
#include "driver/twai.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* Hardware Configuration & Pinout                                            */
/* ========================================================================== */
#define CAN_GW_TX_PIN           GPIO_NUM_16
#define CAN_GW_RX_PIN           GPIO_NUM_17

/* ========================================================================== */
/* CAN Protocol Identifiers (matching CAN_PROTOCOL_SPEC.md)                   */
/* ========================================================================== */
#define CAN_ID_CMD_EMERGENCY_STOP   0x050U  /*!< Highest priority emergency stop */
#define CAN_ID_CMD_DRIVE            0x100U  /*!< Speed, duty & steering command */
#define CAN_ID_CMD_DISTANCE         0x102U  /*!< Target distance run command */
#define CAN_ID_CMD_MOTION_LEASE     0x103U  /*!< Bounded distance task lease */
#define CAN_ID_CMD_MOTION_CANCEL    0x104U  /*!< Cancel one distance task */
#define CAN_ID_CMD_SYSTEM           0x105U  /*!< Fault clear & system control */
#define CAN_ID_CMD_HEARTBEAT        0x110U  /*!< Gateway keep-alive frame */

#define CAN_ID_TEL_DRIVE_STATUS     0x200U  /*!< Velocity, RPM, angle, duty */
#define CAN_ID_TEL_ODOMETRY         0x201U  /*!< Distance & stationary flag */
#define CAN_ID_TEL_SYSTEM_STATUS    0x202U  /*!< States, fault flags, battery, seq */
#define CAN_ID_TEL_MOTION_STATUS    0x203U  /*!< Distance task status */
#define CAN_ID_TEL_MOTION_SPEED_ACK 0x204U  /*!< Authoritative distance speed-update ACK/REJECT */

/* Security Key & Subcommand Codes */
#define CAN_SECURITY_KEY_SYSTEM     0x55AAU
#define SYS_CMD_CLEAR_FAULT         0x01U
#define SYS_CMD_SERVO_ENABLE        0x02U
#define SYS_CMD_SERVO_DISABLE       0x03U
#define SYS_CMD_STEER_CENTER        0x04U
#define SYS_CMD_ARM                 0x05U
#define SYS_CMD_DISARM              0x06U

/* Timing & Freshness Thresholds */
#define CAN_GW_HEARTBEAT_INTERVAL_MS 100U   /*!< 10 Hz heartbeat period */
#define CAN_GW_TEL_DRIVE_TIMEOUT_MS  250U   /*!< 20 Hz telemetry timeout (5x period) */
#define CAN_GW_TEL_ODOM_TIMEOUT_MS   350U   /*!< 10 Hz telemetry timeout */
#define CAN_GW_TEL_SYSTEM_TIMEOUT_MS 350U   /*!< 10 Hz telemetry timeout */
#define CAN_GW_LINK_LOST_TIMEOUT_MS  600U   /*!< Link declared disconnected */
#define CAN_GW_MOTION_STATUS_TIMEOUT_MS 350U
#define CAN_GW_MOTION_LEASE_INTERVAL_MS 30U

#define CAN_GW_MOTION_MIN_DISTANCE_MM 100
#define CAN_GW_MOTION_MAX_DISTANCE_MM 5000
#define CAN_GW_MOTION_MIN_SPEED_MMS 70
#define CAN_GW_MOTION_MAX_SPEED_MMS 900
#define CAN_GW_MOTION_MIN_PWM_PCT   10
#define CAN_GW_MOTION_MAX_PWM_PCT   100
#define CAN_GW_MOTION_DIR_PWM_FLAG  0x80U

/* Error Bitmask Flags */
#define CAN_GW_ERR_NONE             0x00000000U
#define CAN_GW_ERR_NOT_INIT         0x00000001U
#define CAN_GW_ERR_BUS_OFF          0x00000002U
#define CAN_GW_ERR_TX_FULL          0x00000004U
#define CAN_GW_ERR_RX_OVERFLOW      0x00000008U
#define CAN_GW_ERR_DRIVER_FAIL      0x00000010U
#define CAN_GW_ERR_LINK_TIMEOUT     0x00000020U

/* ========================================================================== */
/* Data Structures                                                            */
/* ========================================================================== */

/**
  * @brief CAN Gateway Driver States
  */
typedef enum {
    CAN_GW_STATE_UNINIT = 0,
    CAN_GW_STATE_STOPPED,
    CAN_GW_STATE_RUNNING,
    CAN_GW_STATE_BUS_OFF,
    CAN_GW_STATE_RECOVERING
} CanGatewayState_t;

/**
  * @brief Decoded Drive Telemetry (Frame 0x200)
  */
typedef struct {
    int16_t  wheel_speed_mms;       /*!< Linear wheel speed in mm/s */
    int16_t  motor_rpm;             // Motor RPM
    int16_t  commanded_steer_ddeg;  /*!< Commanded steering in 0.1 deg */
    uint8_t  active_duty;           /*!< Applied PWM duty percentage (0..100) */
    uint8_t  active_dir;            /*!< Direction: 0: Coast, 1: FWD, 2: REV */
    uint32_t last_rx_tick_ms;       /*!< SysTick arrival timestamp */
    bool     is_fresh;              /*!< True if received within timeout */
} DriveTelemetry_t;

/**
  * @brief Decoded Odometry Telemetry (Frame 0x201)
  */
typedef struct {
    int32_t  total_distance_mm;     /*!< Accumulated distance in mm */
    int16_t  last_encoder_delta;    /*!< Most recent 10ms encoder tick delta */
    bool     is_stationary;         /*!< True if shaft confirmed stationary */
    uint8_t  calib_status;          /*!< Bit 0: CPR Verified; bit 1: STM32 supports VELOCITY drive mode (DLC=8) */
    uint32_t last_rx_tick_ms;       /*!< Timestamp */
    bool     is_fresh;              /*!< True if received within timeout */
} OdometryTelemetry_t;

/**
  * @brief Decoded System Status Telemetry (Frame 0x202)
  */
typedef struct {
    uint8_t  motor_state;           /*!< Motor state enum */
    uint8_t  servo_state;           /*!< Servo state enum */
    uint8_t  stm32_link_state;      /*!< CAN link state as seen by STM32 */
    uint8_t  fault_flags;           /*!< Active safety fault flags on STM32 */
    uint16_t battery_mv;            /*!< Battery mV (0 = unmeasured / no ADC sensor) */
    bool     is_battery_valid;      /*!< False if battery is unmeasured */
    uint8_t  vehicle_state;         /*!< Explicit FSM state in v1 extension byte 7 */
    bool     vehicle_state_valid;
    uint8_t  rolling_counter;       /*!< Rolling telemetry sequence counter */
    uint32_t last_rx_tick_ms;       /*!< Timestamp */
    bool     is_fresh;              /*!< True if received within timeout */
} SystemTelemetry_t;

typedef enum {
    MOTION_STATUS_IDLE = 0,
    MOTION_STATUS_ACCEPTED,
    MOTION_STATUS_RUNNING,
    MOTION_STATUS_COMPLETED,
    MOTION_STATUS_CANCELLED,
    MOTION_STATUS_FAULT,
    MOTION_STATUS_REJECTED
} MotionStatusState_t;

typedef struct {
    uint8_t sequence;
    MotionStatusState_t state;
    uint8_t reason;
    uint16_t progress_permille;
    int16_t measured_speed_mms;
    uint32_t last_rx_tick_ms;
    bool is_fresh;
} MotionTelemetry_t;

typedef struct {
    uint8_t sequence;
    uint8_t speed_req_id;
    uint8_t result;          /*!< 0=BASELINE, 1=ACCEPTED, 2=REJECTED */
    bool cutoff_latched;
    uint8_t reject_reason;   /*!< 0=NONE..6=NOT_CALIBRATED */
    uint8_t active_mode;     /*!< 1=PWM, 2=VELOCITY */
    uint16_t active_target;  /*!< duty % (10..100) or speed mm/s (70..900) */
    uint32_t last_rx_tick_ms;
    bool is_fresh;
} MotionSpeedTelemetry_t;

/**
  * @brief Aggregated Telemetry Container
  */
typedef struct {
    DriveTelemetry_t       drive;
    OdometryTelemetry_t    odom;
    SystemTelemetry_t      system;
    MotionTelemetry_t      motion;
    MotionSpeedTelemetry_t motion_speed;
    uint32_t               last_any_rx_tick_ms;
    bool                   is_link_alive;      /*!< True if any frame received within 600 ms */
} TelemetryData_t;

typedef struct {
    int32_t twai_install_result;
    int32_t twai_start_result;
    uint32_t can_tx_attempt_count;
    uint32_t can_tx_success_count;
    uint32_t can_tx_failure_count;
    uint32_t disarm_can_tx_attempt_count;
    uint32_t disarm_can_tx_success_count;
    uint32_t disarm_can_tx_failure_count;
    uint32_t last_disarm_can_tx_tick_ms;
    int32_t last_disarm_can_tx_result;
    uint32_t first_can_tx_tick_ms;
    uint32_t first_can_tx_std_id;
    uint32_t first_can_rx_tick_ms;
    uint32_t first_can_rx_std_id;
    uint32_t first_stm32_telemetry_tick_ms;
    uint32_t first_stm32_telemetry_std_id;
    uint32_t last_stm32_telemetry_age_ms;
    uint32_t can_online_transition_count;
    uint32_t can_online_transition_tick_ms;
    uint32_t stm32_online_transition_count;
    uint32_t stm32_online_transition_tick_ms;
    bool can_online;
    bool stm32_online;
    uint32_t heartbeat_tx_attempts;
    uint32_t heartbeat_tx_enqueued;
    uint32_t heartbeat_tx_failures;
    uint32_t heartbeat_last_schedule_ms;
    uint32_t heartbeat_last_interval_ms;
    uint32_t heartbeat_max_interval_ms;
    uint32_t bus_off_alert_batches;
    uint32_t bus_error_alert_batches;
    uint32_t tx_failed_alert_batches;
    uint32_t err_passive_alert_batches;
    uint32_t rx_queue_full_alert_batches;
    CanGatewayState_t gateway_state;
    twai_status_info_t twai_status;
    bool twai_status_valid;
    uint32_t rx_drive_200;
    uint32_t rx_odom_201;
    uint32_t rx_system_202;
    uint32_t rx_motion_203;
    uint32_t rx_unrecognized_or_invalid;
} CanGatewayDiagnostics_t;

/* ========================================================================== */
/* Public CAN Gateway API                                                     */
/* ========================================================================== */

/**
  * @brief  Initialize the TWAI driver hardware registers, pin routing, and queue.
  * @retval true on success, false on failure.
  */
bool CanGateway_Init(void);

/**
  * @brief  Start the TWAI driver peripheral.
  * @retval true on success, false on failure.
  */
bool CanGateway_Start(void);

/**
  * @brief  Stop the TWAI driver peripheral.
  * @retval true on success, false on failure.
  */
bool CanGateway_Stop(void);

/**
  * @brief  Periodic background processing loop.
  *         Dispatches periodic 100ms heartbeats, reads alerts, checks bus-off
  *         recovery, receives and decodes all inbound telemetry frames non-blocking.
  * @param  current_time_ms Current system timestamp from millis().
  */
void CanGateway_Process(uint32_t current_time_ms);

/**
  * @brief  Send gateway heartbeat frame (ID 0x110, DLC=2).
  * @param  gateway_state State code (0: INIT, 1: READY / RUNNING).
  * @retval true on success, false if TX queue full or driver not running.
  */
bool CanGateway_SendHeartbeat(uint8_t gateway_state);

/**
  * @brief  Pack and send Manual Drive command (ID 0x100, DLC=6).
  * @param  direction 0: Stop/Coast, 1: Forward, 2: Reverse, 3: Brake.
  * @param  duty_pct Commanded duty percentage [0 .. 100%].
  * @param  steer_ddeg Steering angle in deci-degrees [-450 .. +450].
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendDriveCommand(uint8_t direction, uint8_t duty_pct, int16_t steer_ddeg);
/** speed_mode 0=PWM (DLC 6 frame), 1=VELOCITY (DLC 8, duty_pct = ceiling, target_cmps 5..100). */
bool CanGateway_SendDriveCommandEx(uint8_t direction, uint8_t duty_pct, int16_t steer_ddeg,
                                   uint8_t speed_mode, uint16_t target_cmps, bool begin);

/**
  * @brief  Send immediate Stop command (direction=0, duty=0, steer=0).
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendStop(void);

/**
  * @brief  Pack and transmit Emergency Stop frame (ID 0x050, DLC=2).
  * @param  action_code 0x01: Coast, 0x02: Dynamic Brake, 0xFF: Hard Halt.
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendEmergencyStop(uint8_t action_code);

/**
  * @brief  Pack and transmit System Control Command (ID 0x105, DLC=3).
  * @param  subcommand Subcommand code (SYS_CMD_*).
  * @param  security_key Must be CAN_SECURITY_KEY_SYSTEM (0x55AA).
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendSystemCommand(uint8_t subcommand, uint16_t security_key);

/**
  * @brief  Convenience API to send ARM command to STM32.
  * @note   MUST NOT be called automatically on boot or reconnect!
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendArmCommand(void);

/**
  * @brief  Convenience API to send DISARM command to STM32.
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendDisarmCommand(void);

/**
  * @brief  Convenience API to send CLEAR_FAULT command to STM32.
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendClearFaultCommand(void);

/**
  * @brief  Pack and transmit Distance Run command (ID 0x102, DLC=8).
  * @param  distance_mm Target distance in mm.
  * @param  cruise_speed_mms Target speed in mm/s.
  * @param  direction 1: Forward, 2: Reverse.
  * @retval true on success, false otherwise.
  */
bool CanGateway_SendDistanceCommand(int32_t distance_mm, int16_t speed_or_duty,
                                    uint8_t direction, uint8_t sequence, bool is_pwm = false);
bool CanGateway_SendMotionLease(uint8_t sequence, uint8_t counter, int16_t steer_ddeg = 0,
                                uint8_t speed_mode = 0U, uint16_t speed_or_duty = 0U,
                                uint8_t speed_req_id = 0U);
bool CanGateway_SendMotionCancel(uint8_t sequence);
void CanGateway_BeginMotionTask(uint8_t sequence);

/**
  * @brief  Query if CAN link with STM32 is active and healthy.
  * @retval true if alive, false if timed out or bus-off.
  */
bool CanGateway_IsConnected(void);
bool CanGateway_IsTelemetryFresh(void);
uint32_t CanGateway_GetFaultEpoch(void);
void CanGateway_CancelPendingCommands(void);

/**
  * @brief  Query if STM32 reported armed state in recent telemetry.
  * @retval true if armed, false otherwise.
  */
bool CanGateway_IsSTM32Armed(void);

/**
  * @brief  Query if STM32 reported E-Stop latched in recent telemetry.
  * @retval true if E-Stop active, false otherwise.
  */
bool CanGateway_IsSTM32EStopped(void);

/**
  * @brief  Retrieve read-only reference to current telemetry structure.
  * @retval const TelemetryData_t&
  */
const TelemetryData_t& CanGateway_GetTelemetry(void);

/**
  * @brief  Get active gateway error bitmask flags.
  * @retval uint32_t bitmask (CAN_GW_ERR_*).
  */
uint32_t CanGateway_GetErrorFlags(void);
void CanGateway_GetDiagnostics(CanGatewayDiagnostics_t *out);

/**
  * @brief  Clear recoverable error flags.
  */
void CanGateway_ClearErrorFlags(void);

/**
  * @brief  Get current operational state of CAN Gateway driver.
  * @retval CanGatewayState_t
  */
CanGatewayState_t CanGateway_GetState(void);

#ifdef __cplusplus
}
#endif
