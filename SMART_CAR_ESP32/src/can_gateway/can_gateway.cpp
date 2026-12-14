/**
  ******************************************************************************
  * @file    can_gateway.cpp
  * @brief   ESP32 TWAI (CAN Bus) Gateway Implementation for Smart Car DOAN2
  *          Coordinates bi-directional 500 kbps CAN communication with STM32.
  ******************************************************************************
  * @attention
  *
  * Operational Rules & Architectural Responsibilities:
  * 1. Cold boot or reconnect NEVER automatically commands motion or ARM.
  * 2. Heartbeat (0x110) transmitted periodically every 100 ms with rolling 8-bit seq.
  * 3. Telemetry decoded into strongly-typed structures with freshness timestamps.
  * 4. Automatic hardware bus-off detection, recovery initiation, and fault reporting.
  * 5. Honest Telemetry: 0 mV indicates unmeasured battery, not empty battery.
  *
  ******************************************************************************
  */

#include "../../../shared/velocity_envelope.h"
#include "diag/flight_recorder.h"
#include "can_gateway/can_gateway.h"
#include <string.h>
#include "esp_err.h"

/* ========================================================================== */
/* Static Driver State & Storage                                              */
/* ========================================================================== */
static CanGatewayState_t s_driver_state = CAN_GW_STATE_UNINIT;
static uint32_t          s_error_flags  = CAN_GW_ERR_NOT_INIT;

static TelemetryData_t   s_telemetry;
static uint32_t s_fault_epoch = 0;
uint32_t CanGateway_GetFaultEpoch(void) { return s_fault_epoch; }

static uint32_t          s_last_heartbeat_ms = 0;
static uint8_t           s_heartbeat_seq     = 0;
static uint8_t           s_drive_seq         = 0;
static uint8_t           s_estop_seq         = 0;
static uint8_t           s_expected_motion_sequence = 0;
static bool              s_motion_sequence_expected = false;
static uint8_t           s_gateway_state_code = 1; /* AP_RUNNING / READY */
static uint32_t s_heartbeat_tx_attempts = 0;
static uint32_t s_heartbeat_tx_enqueued = 0;
static uint32_t s_heartbeat_tx_failures = 0;
static uint32_t s_heartbeat_last_schedule_ms = 0;
static uint32_t s_heartbeat_last_interval_ms = 0;
static uint32_t s_heartbeat_max_interval_ms = 0;
static uint32_t s_bus_off_alert_batches = 0;
static uint32_t s_bus_error_alert_batches = 0;
static uint32_t s_tx_failed_alert_batches = 0;
static uint32_t s_err_passive_alert_batches = 0;
static uint32_t s_rx_queue_full_alert_batches = 0;
static uint32_t s_rx_drive_200 = 0, s_rx_odom_201 = 0, s_rx_system_202 = 0, s_rx_motion_203 = 0;
static uint32_t s_rx_unrecognized_or_invalid = 0;
static int32_t s_twai_install_result = INT32_MIN;
static int32_t s_twai_start_result = INT32_MIN;
static uint32_t s_can_tx_attempt_count, s_can_tx_success_count, s_can_tx_failure_count;
static uint32_t s_disarm_can_tx_attempt_count, s_disarm_can_tx_success_count, s_disarm_can_tx_failure_count;
static uint32_t s_last_disarm_can_tx_tick;
static int32_t s_last_disarm_can_tx_result = INT32_MIN;
static uint32_t s_first_can_tx_tick, s_first_can_tx_id;
static uint32_t s_first_can_rx_tick, s_first_can_rx_id;
static uint32_t s_first_stm_telemetry_tick, s_first_stm_telemetry_id;
static uint32_t s_can_online_transition_count, s_can_online_transition_tick;
static uint32_t s_stm_online_transition_count, s_stm_online_transition_tick;
static bool s_diag_state_initialized, s_diag_can_online, s_diag_stm_online;
static bool s_first_can_rx_seen, s_first_stm_telemetry_seen;

static void note_can_tx(uint32_t id, esp_err_t result)
{
    const uint32_t now = millis();
    ++s_can_tx_attempt_count;
    if (s_can_tx_attempt_count == 1U) { s_first_can_tx_tick = now; s_first_can_tx_id = id; }
    if (result == ESP_OK) ++s_can_tx_success_count;
    else ++s_can_tx_failure_count;
}

static void update_link_transitions(uint32_t now)
{
    const bool can_online = s_driver_state == CAN_GW_STATE_RUNNING && s_telemetry.is_link_alive;
    const bool stm32_online = s_telemetry.drive.is_fresh && s_telemetry.odom.is_fresh &&
                              s_telemetry.system.is_fresh;
    if (!s_diag_state_initialized) {
        s_diag_state_initialized = true;
        s_diag_can_online = can_online;
        s_diag_stm_online = stm32_online;
    } else {
        if (can_online != s_diag_can_online) {
            s_diag_can_online = can_online;
            ++s_can_online_transition_count;
            s_can_online_transition_tick = now;
        }
        if (stm32_online != s_diag_stm_online) {
            s_diag_stm_online = stm32_online;
            ++s_stm_online_transition_count;
            s_stm_online_transition_tick = now;
        }
    }
}

/* ========================================================================== */
/* Public Control & Lifecycle API Implementation                              */
/* ========================================================================== */

bool CanGateway_Init(void)
{
    s_fault_epoch = 0;
    /* Clear telemetry cache and error flags */
    memset(&s_telemetry, 0, sizeof(s_telemetry));
    s_telemetry.drive.is_fresh  = false;
    s_telemetry.odom.is_fresh   = false;
    s_telemetry.system.is_fresh = false;
    s_telemetry.motion.is_fresh = false;
    s_telemetry.is_link_alive   = false;

    s_last_heartbeat_ms  = 0;
    s_heartbeat_seq      = 0;
    s_drive_seq          = 0;
    s_estop_seq          = 0;
    s_expected_motion_sequence = 0;
    s_motion_sequence_expected = false;
    s_gateway_state_code = 1;
    s_error_flags        = CAN_GW_ERR_NONE;
    s_heartbeat_tx_attempts = s_heartbeat_tx_enqueued = s_heartbeat_tx_failures = 0;
    s_heartbeat_last_schedule_ms = s_heartbeat_last_interval_ms = s_heartbeat_max_interval_ms = 0;
    s_bus_off_alert_batches = s_bus_error_alert_batches = 0;
    s_tx_failed_alert_batches = s_err_passive_alert_batches = s_rx_queue_full_alert_batches = 0;
    s_rx_drive_200 = s_rx_odom_201 = s_rx_system_202 = s_rx_motion_203 = 0;
    s_rx_unrecognized_or_invalid = 0;
    s_twai_install_result = INT32_MIN;
    s_twai_start_result = INT32_MIN;
    s_can_tx_attempt_count = s_can_tx_success_count = s_can_tx_failure_count = 0;
    s_disarm_can_tx_attempt_count = s_disarm_can_tx_success_count = s_disarm_can_tx_failure_count = 0;
    s_last_disarm_can_tx_tick = 0;
    s_last_disarm_can_tx_result = INT32_MIN;
    s_first_can_tx_tick = s_first_can_tx_id = 0;
    s_first_can_rx_tick = s_first_can_rx_id = 0;
    s_first_stm_telemetry_tick = s_first_stm_telemetry_id = 0;
    s_first_can_rx_seen = s_first_stm_telemetry_seen = false;
    s_can_online_transition_count = s_can_online_transition_tick = 0;
    s_stm_online_transition_count = s_stm_online_transition_tick = 0;
    s_diag_state_initialized = true;
    s_diag_can_online = s_diag_stm_online = false;

    /* If driver already installed, uninstall it first to ensure clean state */
    if (s_driver_state != CAN_GW_STATE_UNINIT)
    {
        (void)twai_stop();
        (void)twai_driver_uninstall();
        s_driver_state = CAN_GW_STATE_UNINIT;
    }

    /* 1. General Configuration: GPIO16 (TX), GPIO17 (RX), Normal mode */
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)CAN_GW_TX_PIN,
        (gpio_num_t)CAN_GW_RX_PIN,
        TWAI_MODE_NORMAL
    );
    g_config.tx_queue_len = 10;
    g_config.rx_queue_len = 20;
    g_config.alerts_enabled = TWAI_ALERT_BUS_OFF |
                              TWAI_ALERT_BUS_RECOVERED |
                              TWAI_ALERT_RX_QUEUE_FULL |
                              TWAI_ALERT_TX_FAILED |
                              TWAI_ALERT_ERR_PASS |
                              TWAI_ALERT_BUS_ERROR;

    /* 2. Timing Configuration: 500 kbps (14 TQ, matching STM32 42MHz APB1) */
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();

    /* 3. Filter Configuration: Accept all 11-bit standard IDs */
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    /* Install TWAI hardware driver */
    esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
    s_twai_install_result = (int32_t)err;
    if (err != ESP_OK)
    {
        s_error_flags |= (CAN_GW_ERR_DRIVER_FAIL | CAN_GW_ERR_NOT_INIT);
        s_driver_state = CAN_GW_STATE_UNINIT;
        return false;
    }

    s_driver_state = CAN_GW_STATE_STOPPED;
    return true;
}

bool CanGateway_Start(void)
{
    if (s_driver_state == CAN_GW_STATE_RUNNING)
    {
        return true;
    }

    if (s_driver_state != CAN_GW_STATE_STOPPED)
    {
        s_error_flags |= CAN_GW_ERR_DRIVER_FAIL;
        return false;
    }

    esp_err_t err = twai_start();
    s_twai_start_result = (int32_t)err;
    if (err != ESP_OK)
    {
        s_error_flags |= CAN_GW_ERR_DRIVER_FAIL;
        return false;
    }

    s_driver_state = CAN_GW_STATE_RUNNING;
    return true;
}

bool CanGateway_Stop(void)
{
    if (s_driver_state == CAN_GW_STATE_RUNNING)
    {
        esp_err_t err = twai_stop();
        if (err != ESP_OK)
        {
            s_error_flags |= CAN_GW_ERR_DRIVER_FAIL;
            return false;
        }
        s_driver_state = CAN_GW_STATE_STOPPED;
        s_telemetry.is_link_alive = false;
        s_telemetry.motion.is_fresh = false;
    }
    return true;
}

void CanGateway_Process(uint32_t current_time_ms)
{
    if (s_driver_state == CAN_GW_STATE_UNINIT || s_driver_state == CAN_GW_STATE_STOPPED)
    {
        update_link_transitions(current_time_ms);
        return;
    }

    /* 1. Read and service hardware alerts */
    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, 0) == ESP_OK && alerts != 0)
    {
        if (alerts & TWAI_ALERT_BUS_OFF) ++s_bus_off_alert_batches;
        if (alerts & TWAI_ALERT_BUS_ERROR) ++s_bus_error_alert_batches;
        if (alerts & TWAI_ALERT_TX_FAILED) ++s_tx_failed_alert_batches;
        FlightRecorder_NoteTx(FR_ALERT, 0, 0, 0, alerts);
        if (alerts & TWAI_ALERT_ERR_PASS) ++s_err_passive_alert_batches;
        if (alerts & TWAI_ALERT_RX_QUEUE_FULL) ++s_rx_queue_full_alert_batches;
        if (alerts & (TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_ERROR | TWAI_ALERT_ERR_PASS | TWAI_ALERT_TX_FAILED | TWAI_ALERT_RX_QUEUE_FULL)) ++s_fault_epoch;
        if (alerts & TWAI_ALERT_BUS_OFF)
        {
            s_driver_state = CAN_GW_STATE_BUS_OFF;
            s_error_flags |= CAN_GW_ERR_BUS_OFF;
            s_telemetry.is_link_alive = false;

            /* Initiate recovery immediately */
            if (twai_initiate_recovery() == ESP_OK)
            {
                s_driver_state = CAN_GW_STATE_RECOVERING;
            }
        }

        if (alerts & TWAI_ALERT_BUS_RECOVERED)
        {
            /* Recovery sequence completed by hardware; restart driver */
            if (twai_start() == ESP_OK)
            {
                s_driver_state = CAN_GW_STATE_RUNNING;
                s_error_flags &= ~CAN_GW_ERR_BUS_OFF;
            }
        }

        if (alerts & TWAI_ALERT_RX_QUEUE_FULL)
        {
            s_error_flags |= CAN_GW_ERR_RX_OVERFLOW;
        }

        if (alerts & TWAI_ALERT_TX_FAILED)
        {
            s_error_flags |= CAN_GW_ERR_TX_FULL;
        }
    }

    /* If the bus is in bus-off or recovering, we cannot transmit or receive */
    if (s_driver_state == CAN_GW_STATE_BUS_OFF || s_driver_state == CAN_GW_STATE_RECOVERING)
    {
        s_telemetry.drive.is_fresh  = false;
        s_telemetry.odom.is_fresh   = false;
        s_telemetry.system.is_fresh = false;
        s_telemetry.motion.is_fresh = false;
        s_telemetry.is_link_alive   = false;
        update_link_transitions(current_time_ms);
        return;
    }

    /* 2. Dispatch periodic 100 ms Heartbeat frame */
    if ((current_time_ms - s_last_heartbeat_ms) >= CAN_GW_HEARTBEAT_INTERVAL_MS)
    {
        s_heartbeat_last_interval_ms = current_time_ms - s_last_heartbeat_ms;
        if (s_heartbeat_last_interval_ms > s_heartbeat_max_interval_ms)
            s_heartbeat_max_interval_ms = s_heartbeat_last_interval_ms;
        s_heartbeat_last_schedule_ms = current_time_ms;
        (void)CanGateway_SendHeartbeat(s_gateway_state_code);
        s_last_heartbeat_ms = current_time_ms;
    }

    /* 3. Non-blocking drain of RX queue */
    twai_message_t rx_msg;
    while (twai_receive(&rx_msg, 0) == ESP_OK)
    {
        /* Accept only standard 11-bit data frames */
        if (rx_msg.extd != 0 || rx_msg.rtr != 0)
        {
            ++s_rx_unrecognized_or_invalid;
            continue;
        }
        if (!s_first_can_rx_seen) {
            s_first_can_rx_seen = true;
            s_first_can_rx_tick = current_time_ms;
            s_first_can_rx_id = rx_msg.identifier;
        }

        if (rx_msg.identifier == CAN_ID_TEL_DRIVE_STATUS && rx_msg.data_length_code == 8)
        {
            if (!s_first_stm_telemetry_seen) {
                s_first_stm_telemetry_seen = true;
                s_first_stm_telemetry_tick = current_time_ms;
                s_first_stm_telemetry_id = rx_msg.identifier;
            }
            ++s_rx_drive_200;
            s_telemetry.drive.wheel_speed_mms      = (int16_t)((uint16_t)rx_msg.data[0] | ((uint16_t)rx_msg.data[1] << 8));
            s_telemetry.drive.motor_rpm            = (int16_t)((uint16_t)rx_msg.data[2] | ((uint16_t)rx_msg.data[3] << 8));
            s_telemetry.drive.commanded_steer_ddeg = (int16_t)((uint16_t)rx_msg.data[4] | ((uint16_t)rx_msg.data[5] << 8));
            s_telemetry.drive.active_duty          = rx_msg.data[6];
            s_telemetry.drive.active_dir           = rx_msg.data[7];
            s_telemetry.drive.last_rx_tick_ms      = current_time_ms;
            s_telemetry.drive.is_fresh             = true;

            s_telemetry.last_any_rx_tick_ms        = current_time_ms;
        }
        else if (rx_msg.identifier == CAN_ID_TEL_ODOMETRY && rx_msg.data_length_code == 8)
        {
            if (!s_first_stm_telemetry_seen) {
                s_first_stm_telemetry_seen = true;
                s_first_stm_telemetry_tick = current_time_ms;
                s_first_stm_telemetry_id = rx_msg.identifier;
            }
            ++s_rx_odom_201;
            s_telemetry.odom.total_distance_mm = (int32_t)(
                (uint32_t)rx_msg.data[0] |
                ((uint32_t)rx_msg.data[1] << 8) |
                ((uint32_t)rx_msg.data[2] << 16) |
                ((uint32_t)rx_msg.data[3] << 24)
            );
            s_telemetry.odom.last_encoder_delta = (int16_t)((uint16_t)rx_msg.data[4] | ((uint16_t)rx_msg.data[5] << 8));
            s_telemetry.odom.is_stationary      = (rx_msg.data[6] != 0);
            s_telemetry.odom.calib_status       = rx_msg.data[7];
            s_telemetry.odom.last_rx_tick_ms    = current_time_ms;
            s_telemetry.odom.is_fresh           = true;

            s_telemetry.last_any_rx_tick_ms     = current_time_ms;
        }
        else if (rx_msg.identifier == CAN_ID_TEL_SYSTEM_STATUS && rx_msg.data_length_code == 8)
        {
            if (!s_first_stm_telemetry_seen) {
                s_first_stm_telemetry_seen = true;
                s_first_stm_telemetry_tick = current_time_ms;
                s_first_stm_telemetry_id = rx_msg.identifier;
            }
            ++s_rx_system_202;
            s_telemetry.system.motor_state      = rx_msg.data[0];
            s_telemetry.system.servo_state      = rx_msg.data[1];
            s_telemetry.system.stm32_link_state = rx_msg.data[2];
            s_telemetry.system.fault_flags      = rx_msg.data[3];

            uint16_t batt = (uint16_t)((uint16_t)rx_msg.data[4] | ((uint16_t)rx_msg.data[5] << 8));
            s_telemetry.system.battery_mv       = batt;
            /* Honest Telemetry: 0 mV indicates unmeasured / no ADC sensor installed */
            s_telemetry.system.is_battery_valid = (batt != 0U);

            s_telemetry.system.rolling_counter  = rx_msg.data[6];
            s_telemetry.system.vehicle_state_valid = (rx_msg.data[7] & 0xF8U) == 0x80U;
            s_telemetry.system.vehicle_state = rx_msg.data[7] & 0x07U;
            s_telemetry.system.last_rx_tick_ms  = current_time_ms;
            s_telemetry.system.is_fresh         = true;

            s_telemetry.last_any_rx_tick_ms     = current_time_ms;
        }
        else if (rx_msg.identifier == CAN_ID_TEL_MOTION_STATUS && rx_msg.data_length_code == 8)
        {
            const uint8_t state = rx_msg.data[1];
            const uint16_t progress = (uint16_t)rx_msg.data[3] |
                                      ((uint16_t)rx_msg.data[4] << 8U);
            const int16_t speed = (int16_t)((uint16_t)rx_msg.data[5] |
                                            ((uint16_t)rx_msg.data[6] << 8U));
            if (rx_msg.data[7] == 0U && state <= MOTION_STATUS_REJECTED && rx_msg.data[2] <= 20U && progress <= 1000U &&
                (!s_motion_sequence_expected || rx_msg.data[0] == s_expected_motion_sequence))
            {
                if (!s_first_stm_telemetry_seen) {
                    s_first_stm_telemetry_seen = true;
                    s_first_stm_telemetry_tick = current_time_ms;
                    s_first_stm_telemetry_id = rx_msg.identifier;
                }
                ++s_rx_motion_203;
                s_telemetry.motion.sequence = rx_msg.data[0];
                s_telemetry.motion.state = (MotionStatusState_t)state;
                s_telemetry.motion.reason = rx_msg.data[2];
                s_telemetry.motion.progress_permille = progress;
                s_telemetry.motion.measured_speed_mms = speed;
                s_telemetry.motion.last_rx_tick_ms = current_time_ms;
                s_telemetry.motion.is_fresh = true;
                s_telemetry.last_any_rx_tick_ms = current_time_ms;
            } else ++s_rx_unrecognized_or_invalid;
        }
        else if (rx_msg.identifier == CAN_ID_TEL_MOTION_SPEED_ACK && rx_msg.data_length_code == 8)
        {
            const uint8_t flags = rx_msg.data[2];
            const uint8_t result = flags & 0x03U;
            const uint8_t active_mode = rx_msg.data[4];
            const uint16_t active_target = (uint16_t)rx_msg.data[5] | ((uint16_t)rx_msg.data[6] << 8U);
            if (rx_msg.data[7] == 0U && result <= 2U && (active_mode == 1U || active_mode == 2U) &&
                (!s_motion_sequence_expected || rx_msg.data[0] == s_expected_motion_sequence))
            {
                s_telemetry.motion_speed.sequence = rx_msg.data[0];
                s_telemetry.motion_speed.speed_req_id = rx_msg.data[1];
                s_telemetry.motion_speed.result = result;
                s_telemetry.motion_speed.cutoff_latched = (flags & 0x04U) != 0U;
                s_telemetry.motion_speed.reject_reason = rx_msg.data[3];
                s_telemetry.motion_speed.active_mode = active_mode;
                s_telemetry.motion_speed.active_target = active_target;
                s_telemetry.motion_speed.last_rx_tick_ms = current_time_ms;
                s_telemetry.motion_speed.is_fresh = true;
                s_telemetry.last_any_rx_tick_ms = current_time_ms;
            } else ++s_rx_unrecognized_or_invalid;
        } else {
            ++s_rx_unrecognized_or_invalid;
        }
    }

    /* 4. Evaluate Freshness & Link Health */
    if (s_telemetry.drive.last_rx_tick_ms == 0 ||
        (int32_t)(current_time_ms - s_telemetry.drive.last_rx_tick_ms) > (int32_t)CAN_GW_TEL_DRIVE_TIMEOUT_MS)
    {
        s_telemetry.drive.is_fresh = false;
    }

    if (s_telemetry.odom.last_rx_tick_ms == 0 ||
        (int32_t)(current_time_ms - s_telemetry.odom.last_rx_tick_ms) > (int32_t)CAN_GW_TEL_ODOM_TIMEOUT_MS)
    {
        s_telemetry.odom.is_fresh = false;
    }

    if (s_telemetry.system.last_rx_tick_ms == 0 ||
        (int32_t)(current_time_ms - s_telemetry.system.last_rx_tick_ms) > (int32_t)CAN_GW_TEL_SYSTEM_TIMEOUT_MS)
    {
        s_telemetry.system.is_fresh = false;
    }

    if (s_telemetry.motion.last_rx_tick_ms == 0 ||
        (int32_t)(current_time_ms - s_telemetry.motion.last_rx_tick_ms) > (int32_t)CAN_GW_MOTION_STATUS_TIMEOUT_MS)
    {
        s_telemetry.motion.is_fresh = false;
    }

    if (s_telemetry.last_any_rx_tick_ms != 0 &&
        (int32_t)(current_time_ms - s_telemetry.last_any_rx_tick_ms) <= (int32_t)CAN_GW_LINK_LOST_TIMEOUT_MS)
    {
        s_telemetry.is_link_alive = true;
        s_error_flags &= ~CAN_GW_ERR_LINK_TIMEOUT;
    }
    else
    {
        s_telemetry.is_link_alive = false;
        s_error_flags |= CAN_GW_ERR_LINK_TIMEOUT;
    }

    update_link_transitions(current_time_ms);
}

/* ========================================================================== */
/* Transmission Helper API Implementation                                     */
/* ========================================================================== */

bool CanGateway_SendHeartbeat(uint8_t gateway_state)
{
    if (s_driver_state != CAN_GW_STATE_RUNNING)
    {
        ++s_heartbeat_tx_attempts;
        ++s_heartbeat_tx_failures;
        return false;
    }

    twai_message_t tx_msg;
    memset(&tx_msg, 0, sizeof(tx_msg));

    tx_msg.identifier       = CAN_ID_CMD_HEARTBEAT;
    tx_msg.extd             = 0;
    tx_msg.ss               = 1; /* Single-shot: a failed frame cannot retry indefinitely. */
    tx_msg.rtr              = 0;
    tx_msg.data_length_code = 2;
    tx_msg.data[0]          = gateway_state;
    tx_msg.data[1]          = s_heartbeat_seq++; /* Naturally rolls over 255 -> 0 */

    ++s_heartbeat_tx_attempts;
    esp_err_t err = twai_transmit(&tx_msg, 0);
    note_can_tx(tx_msg.identifier, err);
    if (err != ESP_OK)
    {
        ++s_heartbeat_tx_failures;
        s_error_flags |= CAN_GW_ERR_TX_FULL;
        return false;
    }

    ++s_heartbeat_tx_enqueued;
    return true;
}

bool CanGateway_SendDriveCommand(uint8_t direction, uint8_t duty_pct, int16_t steer_ddeg)
{
    return CanGateway_SendDriveCommandEx(direction, duty_pct, steer_ddeg, 0U, 0U, false);
}

bool CanGateway_SendDriveCommandEx(uint8_t direction, uint8_t duty_pct, int16_t steer_ddeg,
                                   uint8_t speed_mode, uint16_t target_cmps, bool begin)
{
    if (s_driver_state != CAN_GW_STATE_RUNNING)
    {
        return false;
    }

    if (direction > 3U) return false;
    if (speed_mode > 1U) return false;
    bool wide = false;
    if (speed_mode == 1U) {
        const uint8_t flags = s_telemetry.odom.calib_status;
        const bool engineering = VelocityEngineering_Status(flags);
        const bool nominal = VelocityNominal_Status(flags);
        if (!s_telemetry.odom.is_fresh || (!engineering && !nominal && (flags & VELOCITY_READY_MASK) != VELOCITY_READY_MASK)) return false;
        if (direction != 1U && direction != 2U) return false;
        const uint32_t limits = engineering ? VelocityEngineering_Limits(direction) : VelocityEnvelope_Limits(direction);
        if (!duty_pct || duty_pct > VELOCITY_DUTY_CEILING_PCT || !VelocityEnvelope_Contains(limits, target_cmps)) return false;
        wide = (flags & VELOCITY_CAP_WIDE) != 0U;
        if (!wide && target_cmps > VELOCITY_LEGACY_MAX_CMPS) return false;
    } else if (target_cmps != 0U || begin) return false;
    /* Clamp parameters to valid ranges */
    if (duty_pct > 100U)
    {
        duty_pct = 100U;
    }

    if (steer_ddeg < -450)
    {
        steer_ddeg = -450;
    }
    else if (steer_ddeg > 450)
    {
        steer_ddeg = 450;
    }

    twai_message_t tx_msg;
    memset(&tx_msg, 0, sizeof(tx_msg));

    tx_msg.identifier       = CAN_ID_CMD_DRIVE;
    tx_msg.extd             = 0;
    tx_msg.ss               = 1; /* Single-shot: a failed frame cannot retry indefinitely. */
    tx_msg.rtr              = 0;
    tx_msg.data_length_code = (speed_mode == 0U) ? 6 : 8;
    tx_msg.data[0]          = direction;
    tx_msg.data[1]          = duty_pct;
    tx_msg.data[2]          = (uint8_t)((uint16_t)steer_ddeg & 0xFF);
    tx_msg.data[3]          = (uint8_t)(((uint16_t)steer_ddeg >> 8) & 0xFF);
    tx_msg.data[4]          = s_drive_seq++;
    tx_msg.data[5]          = wide ? VelocityWide_Meta(target_cmps, begin) : 0U;
    if (tx_msg.data_length_code == 8) { tx_msg.data[6] = wide ? VELOCITY_MODE_WIDE : speed_mode; tx_msg.data[7] = (uint8_t)target_cmps; }

    esp_err_t err = twai_transmit(&tx_msg, 0);
    note_can_tx(tx_msg.identifier, err);
    FlightRecorder_NoteTx(FR_TXD, (uint8_t)err, direction, duty_pct, 0);
    if (err != ESP_OK)
    {
        s_error_flags |= CAN_GW_ERR_TX_FULL;
        return false;
    }

    return true;
}

bool CanGateway_SendStop(void)
{
    /* Direction 0 (Coast/Stop), 0% duty, straight 0 ddeg steering */
    return CanGateway_SendDriveCommand(0, 0, 0);
}

bool CanGateway_SendEmergencyStop(uint8_t action_code)
{
    if (s_driver_state != CAN_GW_STATE_RUNNING)
    {
        return false;
    }

    twai_message_t tx_msg;
    memset(&tx_msg, 0, sizeof(tx_msg));

    tx_msg.identifier       = CAN_ID_CMD_EMERGENCY_STOP;
    tx_msg.extd             = 0;
    tx_msg.ss               = 1; /* Single-shot: a failed frame cannot retry indefinitely. */
    tx_msg.rtr              = 0;
    tx_msg.data_length_code = 2;
    tx_msg.data[0]          = action_code;
    tx_msg.data[1]          = s_estop_seq++;

    esp_err_t err = twai_transmit(&tx_msg, 0);
    note_can_tx(tx_msg.identifier, err);
    if (err != ESP_OK)
    {
        s_error_flags |= CAN_GW_ERR_TX_FULL;
        return false;
    }

    return true;
}

bool CanGateway_SendSystemCommand(uint8_t subcommand, uint16_t security_key)
{
    if (s_driver_state != CAN_GW_STATE_RUNNING)
    {
        if (subcommand == SYS_CMD_DISARM) {
            ++s_disarm_can_tx_attempt_count; ++s_disarm_can_tx_failure_count;
            s_last_disarm_can_tx_tick = millis(); s_last_disarm_can_tx_result = -1;
        }
        return false;
    }

    twai_message_t tx_msg;
    memset(&tx_msg, 0, sizeof(tx_msg));

    tx_msg.identifier       = CAN_ID_CMD_SYSTEM;
    tx_msg.extd             = 0;
    tx_msg.ss               = 1; /* Single-shot: a failed frame cannot retry indefinitely. */
    tx_msg.rtr              = 0;
    tx_msg.data_length_code = 3;
    tx_msg.data[0]          = subcommand;
    tx_msg.data[1]          = (uint8_t)(security_key & 0xFF);
    tx_msg.data[2]          = (uint8_t)((security_key >> 8) & 0xFF);

    esp_err_t err = twai_transmit(&tx_msg, 0);
    note_can_tx(tx_msg.identifier, err);
    if (subcommand == SYS_CMD_DISARM) {
        ++s_disarm_can_tx_attempt_count;
        s_last_disarm_can_tx_tick = millis();
        s_last_disarm_can_tx_result = (int32_t)err;
        if (err == ESP_OK) ++s_disarm_can_tx_success_count;
        else ++s_disarm_can_tx_failure_count;
    }
    if (err != ESP_OK)
    {
        s_error_flags |= CAN_GW_ERR_TX_FULL;
        return false;
    }

    return true;
}

bool CanGateway_SendArmCommand(void)
{
    return CanGateway_SendSystemCommand(SYS_CMD_ARM, CAN_SECURITY_KEY_SYSTEM);
}

bool CanGateway_SendDisarmCommand(void)
{
    return CanGateway_SendSystemCommand(SYS_CMD_DISARM, CAN_SECURITY_KEY_SYSTEM);
}

bool CanGateway_SendClearFaultCommand(void)
{
    return CanGateway_SendSystemCommand(SYS_CMD_CLEAR_FAULT, CAN_SECURITY_KEY_SYSTEM);
}

bool CanGateway_SendDistanceCommand(int32_t distance_mm, int16_t speed_or_duty,
                                    uint8_t direction, uint8_t sequence, bool is_pwm)
{
    const bool param_ok = is_pwm
        ? (speed_or_duty >= CAN_GW_MOTION_MIN_PWM_PCT && speed_or_duty <= CAN_GW_MOTION_MAX_PWM_PCT)
        : (speed_or_duty >= CAN_GW_MOTION_MIN_SPEED_MMS && speed_or_duty <= CAN_GW_MOTION_MAX_SPEED_MMS);
    if (s_driver_state != CAN_GW_STATE_RUNNING ||
        distance_mm < CAN_GW_MOTION_MIN_DISTANCE_MM || distance_mm > CAN_GW_MOTION_MAX_DISTANCE_MM ||
        !param_ok ||
        (direction != 1U && direction != 2U))
    {
        return false;
    }

    twai_message_t tx_msg;
    memset(&tx_msg, 0, sizeof(tx_msg));

    tx_msg.identifier       = CAN_ID_CMD_DISTANCE;
    tx_msg.extd             = 0;
    tx_msg.ss               = 1; /* Single-shot: a failed frame cannot retry indefinitely. */
    tx_msg.rtr              = 0;
    tx_msg.data_length_code = 8;

    tx_msg.data[0] = (uint8_t)((uint32_t)distance_mm & 0xFF);
    tx_msg.data[1] = (uint8_t)(((uint32_t)distance_mm >> 8) & 0xFF);
    tx_msg.data[2] = (uint8_t)(((uint32_t)distance_mm >> 16) & 0xFF);
    tx_msg.data[3] = (uint8_t)(((uint32_t)distance_mm >> 24) & 0xFF);

    tx_msg.data[4] = (uint8_t)((uint16_t)speed_or_duty & 0xFF);
    tx_msg.data[5] = (uint8_t)(((uint16_t)speed_or_duty >> 8) & 0xFF);

    tx_msg.data[6] = is_pwm ? (uint8_t)(direction | CAN_GW_MOTION_DIR_PWM_FLAG) : direction;
    tx_msg.data[7] = sequence;

    esp_err_t err = twai_transmit(&tx_msg, 0);
    note_can_tx(tx_msg.identifier, err);
    if (err != ESP_OK)
    {
        s_error_flags |= CAN_GW_ERR_TX_FULL;
        return false;
    }

    return true;
}

bool CanGateway_SendMotionLease(uint8_t sequence, uint8_t counter, int16_t steer_ddeg,
                                uint8_t speed_mode, uint16_t speed_or_duty, uint8_t speed_req_id)
{
    if (s_driver_state != CAN_GW_STATE_RUNNING) return false;
    if (steer_ddeg < -350) steer_ddeg = -350;
    else if (steer_ddeg > 350) steer_ddeg = 350;
    twai_message_t tx_msg;
    memset(&tx_msg, 0, sizeof(tx_msg));
    tx_msg.identifier = CAN_ID_CMD_MOTION_LEASE;
    tx_msg.ss = 0; /* Allow CAN hardware arbitration retry for periodic safety leases. */
    tx_msg.data[0] = sequence;
    tx_msg.data[1] = counter;
    tx_msg.data[2] = (uint8_t)((uint16_t)steer_ddeg & 0xFFU);
    tx_msg.data[3] = (uint8_t)(((uint16_t)steer_ddeg >> 8U) & 0xFFU);
    if (speed_mode == 1U || speed_mode == 2U) {
        tx_msg.data_length_code = 8;
        tx_msg.data[4] = speed_mode;
        tx_msg.data[5] = (uint8_t)(speed_or_duty & 0xFFU);
        tx_msg.data[6] = (uint8_t)((speed_or_duty >> 8U) & 0xFFU);
        tx_msg.data[7] = speed_req_id;
    } else {
        tx_msg.data_length_code = 4;
    }
    esp_err_t err = twai_transmit(&tx_msg, 0);
    note_can_tx(tx_msg.identifier, err);
    if (err != ESP_OK) {
        s_error_flags |= CAN_GW_ERR_TX_FULL;
        return false;
    }
    return true;
}

bool CanGateway_SendMotionCancel(uint8_t sequence)
{
    if (s_driver_state != CAN_GW_STATE_RUNNING) return false;
    twai_message_t tx_msg;
    memset(&tx_msg, 0, sizeof(tx_msg));
    tx_msg.identifier = CAN_ID_CMD_MOTION_CANCEL;
    tx_msg.ss = 1;
    tx_msg.data_length_code = 1;
    tx_msg.data[0] = sequence;
    esp_err_t err = twai_transmit(&tx_msg, 0);
    note_can_tx(tx_msg.identifier, err);
    if (err != ESP_OK) {
        s_error_flags |= CAN_GW_ERR_TX_FULL;
        return false;
    }
    return true;
}

void CanGateway_BeginMotionTask(uint8_t sequence)
{
    s_expected_motion_sequence = sequence;
    s_motion_sequence_expected = true;
    s_telemetry.motion.sequence = sequence;
    s_telemetry.motion.state = MOTION_STATUS_IDLE;
    s_telemetry.motion.reason = 0U;
    s_telemetry.motion.progress_permille = 0U;
    s_telemetry.motion.measured_speed_mms = 0;
    s_telemetry.motion.last_rx_tick_ms = millis();
    s_telemetry.motion.is_fresh = false;
    memset(&s_telemetry.motion_speed, 0, sizeof(s_telemetry.motion_speed));
    s_telemetry.motion_speed.sequence = sequence;
    s_telemetry.motion_speed.is_fresh = false;
}

/* ========================================================================== */
/* Query & Accessor Implementation                                            */
/* ========================================================================== */

bool CanGateway_IsConnected(void)
{
    return (s_driver_state == CAN_GW_STATE_RUNNING) && s_telemetry.is_link_alive;
}

bool CanGateway_IsTelemetryFresh(void)
{
    uint32_t now = millis();
    return CanGateway_IsConnected() && s_telemetry.drive.is_fresh && s_telemetry.odom.is_fresh &&
           s_telemetry.system.is_fresh &&
           (now - s_telemetry.drive.last_rx_tick_ms) <= CAN_GW_TEL_DRIVE_TIMEOUT_MS &&
           (now - s_telemetry.odom.last_rx_tick_ms) <= CAN_GW_TEL_ODOM_TIMEOUT_MS &&
           (now - s_telemetry.system.last_rx_tick_ms) <= CAN_GW_TEL_SYSTEM_TIMEOUT_MS;
}

void CanGateway_CancelPendingCommands(void)
{
    if (s_driver_state == CAN_GW_STATE_RUNNING) (void)twai_clear_transmit_queue();
}

bool CanGateway_IsSTM32Armed(void)
{
    uint8_t state = s_telemetry.system.vehicle_state;
    return CanGateway_IsTelemetryFresh() && s_telemetry.system.vehicle_state_valid &&
           state >= 2U && state <= 5U && s_telemetry.system.servo_state == 2U &&
           (s_telemetry.system.fault_flags & (uint8_t)~0x02U) == 0U;
}

bool CanGateway_IsSTM32EStopped(void)
{
    /* STM32 has E-Stop active if telemetry is fresh and bit 0 of fault_flags is 1 */
    return s_telemetry.system.is_fresh &&
           ((s_telemetry.system.fault_flags & 0x01U) != 0U);
}

const TelemetryData_t& CanGateway_GetTelemetry(void)
{
    return s_telemetry;
}

uint32_t CanGateway_GetErrorFlags(void)
{
    return s_error_flags;
}

void CanGateway_GetDiagnostics(CanGatewayDiagnostics_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->twai_install_result = s_twai_install_result;
    out->twai_start_result = s_twai_start_result;
    out->can_tx_attempt_count = s_can_tx_attempt_count;
    out->can_tx_success_count = s_can_tx_success_count;
    out->can_tx_failure_count = s_can_tx_failure_count;
    out->disarm_can_tx_attempt_count = s_disarm_can_tx_attempt_count;
    out->disarm_can_tx_success_count = s_disarm_can_tx_success_count;
    out->disarm_can_tx_failure_count = s_disarm_can_tx_failure_count;
    out->last_disarm_can_tx_tick_ms = s_last_disarm_can_tx_tick;
    out->last_disarm_can_tx_result = s_last_disarm_can_tx_result;
    out->first_can_tx_tick_ms = s_first_can_tx_tick;
    out->first_can_tx_std_id = s_first_can_tx_id;
    out->first_can_rx_tick_ms = s_first_can_rx_tick;
    out->first_can_rx_std_id = s_first_can_rx_id;
    out->first_stm32_telemetry_tick_ms = s_first_stm_telemetry_tick;
    out->first_stm32_telemetry_std_id = s_first_stm_telemetry_id;
    out->last_stm32_telemetry_age_ms = s_telemetry.system.last_rx_tick_ms != 0U
        ? millis() - s_telemetry.system.last_rx_tick_ms : UINT32_MAX;
    out->can_online = CanGateway_IsConnected();
    out->stm32_online = CanGateway_IsTelemetryFresh();
    out->can_online_transition_count = s_can_online_transition_count;
    out->can_online_transition_tick_ms = s_can_online_transition_tick;
    out->stm32_online_transition_count = s_stm_online_transition_count;
    out->stm32_online_transition_tick_ms = s_stm_online_transition_tick;
    out->heartbeat_tx_attempts = s_heartbeat_tx_attempts;
    out->heartbeat_tx_enqueued = s_heartbeat_tx_enqueued;
    out->heartbeat_tx_failures = s_heartbeat_tx_failures;
    out->heartbeat_last_schedule_ms = s_heartbeat_last_schedule_ms;
    out->heartbeat_last_interval_ms = s_heartbeat_last_interval_ms;
    out->heartbeat_max_interval_ms = s_heartbeat_max_interval_ms;
    out->bus_off_alert_batches = s_bus_off_alert_batches;
    out->bus_error_alert_batches = s_bus_error_alert_batches;
    out->tx_failed_alert_batches = s_tx_failed_alert_batches;
    out->err_passive_alert_batches = s_err_passive_alert_batches;
    out->rx_queue_full_alert_batches = s_rx_queue_full_alert_batches;
    out->gateway_state = s_driver_state;
    out->twai_status_valid = s_driver_state != CAN_GW_STATE_UNINIT &&
                             s_driver_state != CAN_GW_STATE_STOPPED &&
                             twai_get_status_info(&out->twai_status) == ESP_OK;
    out->rx_drive_200 = s_rx_drive_200;
    out->rx_odom_201 = s_rx_odom_201;
    out->rx_system_202 = s_rx_system_202;
    out->rx_motion_203 = s_rx_motion_203;
    out->rx_unrecognized_or_invalid = s_rx_unrecognized_or_invalid;
}

void CanGateway_ClearErrorFlags(void)
{
    /* Clear transient flags only; active persistent flags (BUS_OFF, LINK_TIMEOUT) remain */
    s_error_flags &= (CAN_GW_ERR_BUS_OFF | CAN_GW_ERR_LINK_TIMEOUT | CAN_GW_ERR_NOT_INIT);
}

CanGatewayState_t CanGateway_GetState(void)
{
    return s_driver_state;
}
