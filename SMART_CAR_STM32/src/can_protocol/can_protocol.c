/**
  ******************************************************************************
  * @file    can_protocol.c
  * @brief   CAN Bus 2.0A Protocol & Telemetry Driver Implementation for STM32F446RE
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Hardware & Transceiver:
  * - STM32 NUCLEO-F446RE: PB8 (CAN1_RX), PB9 (CAN1_TX)
  * - Transceiver: SN65HVD230 (3.3V)
  * - Bitrate: 500 kbps (CAN 2.0A Standard 11-Bit Identifiers)
  *
  * Functional Safety Notice:
  * In this module, received CAN frames update internal command caches and link
  * state flags only. They DO NOT directly actuate motor or servo outputs.
  *
  ******************************************************************************
  */

#include "../../../shared/velocity_envelope.h"
#include "can_protocol.h"
#include "speed_controller.h"
#include "motor.h"
#include "encoder.h"
#include "vehicle.h"
#include "servo.h"
#include "vehicle.h"
#include "safety.h"
#include <string.h>

/* External CAN1 handle defined in Core/Src/main.c */
extern CAN_HandleTypeDef hcan1;

/* Module private state variables */
static volatile CAN_LinkState_t s_link_state            = CAN_LINK_DISCONNECTED;
static volatile uint8_t         s_fault_flags           = CAN_FAULT_FLAG_NONE;

static volatile uint32_t        s_last_rx_tick          = 0U;
static volatile uint32_t        s_last_cmd_tick         = 0U;
static volatile bool            s_cmd_tick_valid        = false;   /* explicit validity: tick 0 is a legal HAL tick after wrap */
static volatile uint32_t        s_last_heartbeat_tick   = 0U;
static volatile uint32_t        s_heartbeat_rx_count    = 0U;
static volatile uint32_t        s_rx_activity_count     = 0U;
static volatile uint32_t        s_rx_error_count        = 0U;
static volatile uint32_t        s_rx_overrun_count      = 0U;
static volatile uint32_t        s_disarm_command_rx_count = 0U;
static volatile uint32_t        s_bus_off_count         = 0U;
static volatile uint32_t        s_error_callback_count  = 0U;
static volatile uint32_t        s_telemetry_tx_attempt_count = 0U;
static volatile uint32_t        s_telemetry_tx_success_count = 0U;
static volatile uint32_t        s_telemetry_tx_failure_count = 0U;
static volatile uint32_t        s_first_rx_tick = 0U;
static volatile uint32_t        s_first_rx_std_id = 0U;
static volatile uint32_t        s_first_telemetry_tx_tick = 0U;
static volatile uint32_t        s_first_telemetry_tx_std_id = 0U;
static volatile uint32_t        s_can_notification_status = UINT32_MAX;
static volatile uint32_t        s_can_start_status = UINT32_MAX;
static volatile uint8_t         s_first_rx_seen = 0U;
static volatile uint8_t         s_first_telemetry_tx_seen = 0U;
static volatile bool            s_bus_off_active        = false;
static volatile uint8_t         s_first_bus_fault_seen  = 0U;
static volatile uint8_t         s_first_bus_fault_reason = CAN_BUS_FAULT_NONE;
static volatile uint32_t        s_first_bus_fault_tx_id = 0U;
static volatile uint32_t        s_first_bus_fault_tick = 0U;
static volatile uint32_t        s_first_bus_fault_hal = 0U;
static volatile uint32_t        s_first_bus_fault_esr = 0U;
static volatile uint32_t        s_bus_fault_event_count = 0U;
static volatile uint32_t        s_last_bus_fault_tick = 0U;
static volatile uint32_t        s_last_bus_fault_hal = 0U;
static volatile uint32_t        s_last_bus_fault_esr = 0U;
static volatile uint32_t        s_last_bus_fault_tx_id = 0U;
static volatile uint8_t         s_last_bus_fault_reason = CAN_BUS_FAULT_NONE;

static uint32_t                 s_last_tel_drive_tick   = 0U;
static uint32_t                 s_last_tel_odom_tick    = 0U;
static uint32_t                 s_last_tel_sys_tick     = 0U;

static uint8_t                  s_tel_rolling_counter   = 0U;
static bool s_rx_sequence_initialized;
static uint8_t s_rx_sequence;
static volatile CAN_DriveForensics_t s_drvf;          /* written in ISR only (bounded, no printf, no alloc) */
static volatile CAN_TimeoutSnapshot_t s_tosnap;       /* written once by main loop, survives Disarm/Invalidate */
static void drvf_reject(uint8_t reason, uint32_t now, uint8_t seq, uint8_t delta, uint8_t dir, uint8_t dlc, uint8_t mode)
{
    ++s_drvf.rej_total;
    CAN_DrvRejEvent_t *e = (CAN_DrvRejEvent_t *)&s_drvf.ring[s_drvf.ring_head];
    e->tick_ms = now; e->seq = seq; e->rx_seq = s_rx_sequence; e->delta = delta; e->dir = dir; e->dlc = dlc;
    e->mode = mode; e->reason = reason; e->init = s_rx_sequence_initialized ? 1U : 0U;
    e->since_acc_ms = s_drvf.last_acc_tick ? (now - s_drvf.last_acc_tick) : 0xFFFFFFFFUL;
    s_drvf.ring_head = (uint8_t)((s_drvf.ring_head + 1U) % CAN_DRV_REJ_RING);
    if (s_drvf.ring_count < CAN_DRV_REJ_RING) ++s_drvf.ring_count;
}

/* Parsed Inbound Command Buffers (Updated atomically in ISR) */
static volatile CAN_DriveCommand_t    s_drive_cmd;
static volatile CAN_DistanceCommand_t s_distance_cmd;
static volatile CAN_DistanceLease_t   s_distance_lease;
static volatile CAN_DistanceCancel_t  s_distance_cancel;
static volatile CAN_EStopCommand_t    s_estop_cmd;

/* Asynchronous request flags between ISR and Main / Vehicle / Safety */
static volatile bool s_arm_requested         = false;
static volatile bool s_disarm_requested      = false;
static volatile bool s_clear_fault_requested = false;

/* Capture a single, nonblocking snapshot at the first latch assertion. This
 * helper is used from both foreground code and HAL ISR callbacks; no UART or
 * HAL transmit operation is performed here. */
static void CAN_RecordFirstBusFault(CAN_BusFaultReason_t reason, uint32_t hal_error,
                                    uint32_t tx_id)
{
    const uint32_t event_tick = HAL_GetTick();
    const uint32_t event_esr = (hcan1.Instance != NULL) ? hcan1.Instance->ESR : 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ++s_bus_fault_event_count;
    s_last_bus_fault_tick = event_tick;
    s_last_bus_fault_hal = hal_error;
    s_last_bus_fault_esr = event_esr;
    s_last_bus_fault_reason = (uint8_t)reason;
    s_last_bus_fault_tx_id = tx_id;
    if (s_first_bus_fault_seen == 0U)
    {
        s_first_bus_fault_tick = event_tick;
        s_first_bus_fault_hal = hal_error;
        s_first_bus_fault_esr = event_esr;
        s_first_bus_fault_reason = (uint8_t)reason;
        s_first_bus_fault_tx_id = tx_id;
        s_first_bus_fault_seen = 1U;
    }
    /* Startup peer-sync protection: before the first valid CAN frame arrives from ESP32
     * while safely DISARMED, transient non-bus-off ACK/bus errors must not permanently
     * latch fault 0x06. Once peer traffic has been observed, every bus error latches. */
    const bool pre_peer_startup = (s_first_rx_seen == 0U) &&
                                  (Vehicle_GetState() == VEHICLE_STATE_DISARMED) &&
                                  (reason == CAN_BUS_FAULT_HAL_CALLBACK) &&
                                  ((hal_error & HAL_CAN_ERROR_BOF) == 0U);
    if (!pre_peer_startup)
    {
        s_fault_flags |= CAN_FAULT_FLAG_BUS_ERROR;
    }
    __set_PRIMASK(primask);
}

/* ========================================================================== */
/* Low-Level CAN Filter & Transmission Helpers                                */
/* ========================================================================== */

/**
  * @brief Configure bxCAN filter bank 0 in 32-bit mask mode to receive standard frames
  */
static CAN_Status_t CAN_ConfigureFilter(void)
{
    CAN_FilterTypeDef sFilterConfig;

    sFilterConfig.FilterBank           = 0U;
    sFilterConfig.FilterMode           = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale          = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh         = 0x0000U;
    sFilterConfig.FilterIdLow          = 0x0000U;
    sFilterConfig.FilterMaskIdHigh     = 0x0000U;
    sFilterConfig.FilterMaskIdLow      = 0x0000U;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation     = CAN_FILTER_ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
    {
        return CAN_STATUS_ERROR;
    }
    return CAN_STATUS_OK;
}

/**
  * @brief Send a raw CAN frame non-blocking if mailbox is available
  */
static CAN_Status_t CAN_SendFrame(uint32_t std_id, uint8_t dlc, const uint8_t *data)
{
    const bool telemetry = std_id >= CAN_ID_TEL_DRIVE_STATUS && std_id <= CAN_ID_TEL_DISTANCE_SPEED_ACK;
    if (telemetry) ++s_telemetry_tx_attempt_count;
    if (data == NULL || dlc > 8U)
    {
        if (telemetry) ++s_telemetry_tx_failure_count;
        return CAN_STATUS_INVALID_PARAM;
    }

    /* A bus-off state is already latched and recorded by CAN_Protocol_Process
     * / the HAL callback. Do not keep filling the diagnostic event counter
     * with futile telemetry TX attempts while bxCAN cannot transmit. */
    if ((hcan1.Instance->ESR & CAN_ESR_BOFF) != 0U)
    {
        if (telemetry) ++s_telemetry_tx_failure_count;
        return CAN_STATUS_ERROR;
    }

    /* Verify if any TX mailbox is free */
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
        if (telemetry) ++s_telemetry_tx_failure_count;
        CAN_RecordFirstBusFault(CAN_BUS_FAULT_TX_MAILBOX_FULL, HAL_CAN_GetError(&hcan1), std_id);
        return CAN_STATUS_MAILBOX_FULL;
    }

    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox;

    tx_header.StdId              = std_id;
    tx_header.ExtId              = 0U;
    tx_header.IDE                = CAN_ID_STD;
    tx_header.RTR                = CAN_RTR_DATA;
    tx_header.DLC                = dlc;
    tx_header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan1, &tx_header, (uint8_t *)data, &tx_mailbox) != HAL_OK)
    {
        if (telemetry) ++s_telemetry_tx_failure_count;
        CAN_RecordFirstBusFault(CAN_BUS_FAULT_TX_ADD_FAILED, HAL_CAN_GetError(&hcan1), std_id);
        return CAN_STATUS_ERROR;
    }

    if (telemetry)
    {
        ++s_telemetry_tx_success_count;
        if (s_first_telemetry_tx_seen == 0U)
        {
            s_first_telemetry_tx_tick = HAL_GetTick();
            s_first_telemetry_tx_std_id = std_id;
            s_first_telemetry_tx_seen = 1U;
        }
    }

    return CAN_STATUS_OK;
}

/* ========================================================================== */
/* Public Control & Lifecycle API Implementation                              */
/* ========================================================================== */

static void tosnap_freeze(uint32_t loop_tick, uint8_t source)
{
    /* Observe-only: freezes the FIRST timeout evidence; never alters any decision. */
    const uint32_t lc = s_last_cmd_tick;
    const bool negative = s_cmd_tick_valid && ((int32_t)(loop_tick - lc)) < 0;
    if (s_tosnap.frozen) { ++s_tosnap.later_timeouts; return; }
    uint8_t sl = 0U; bool si = false; Safety_GetSequenceState(&sl, &si);
    s_tosnap.source = source;
    s_tosnap.loop_tick_ms = loop_tick; s_tosnap.fresh_tick_ms = HAL_GetTick();
    s_tosnap.last_cmd_tick_ms = lc; s_tosnap.raw_age_ms = loop_tick - lc;
    s_tosnap.signed_age_ms = (int32_t)(loop_tick - lc); s_tosnap.signed_age_negative = negative ? 1U : 0U;
    s_tosnap.drive_rx_tick_ms = s_drive_cmd.rx_timestamp_ms; s_tosnap.last_rx_tick_ms = s_last_rx_tick;
    s_tosnap.heartbeat_tick_ms = s_last_heartbeat_tick; s_tosnap.protocol_faults = s_fault_flags;
    s_tosnap.safety_faults = Safety_GetFaultFlags(); s_tosnap.link_state = (uint8_t)s_link_state;
    s_tosnap.vehicle_state = (uint8_t)Vehicle_GetState(); s_tosnap.armed = Vehicle_IsArmed() ? 1U : 0U;
    s_tosnap.rx_seq = s_rx_sequence; s_tosnap.rx_seq_init = s_rx_sequence_initialized ? 1U : 0U;
    s_tosnap.safety_seq = sl; s_tosnap.safety_seq_init = si ? 1U : 0U; s_tosnap.is_fresh = s_drive_cmd.is_fresh ? 1U : 0U;
    s_tosnap.rx_overrun = s_rx_overrun_count; s_tosnap.rx_error = s_rx_error_count;
    s_tosnap.rej_total = s_drvf.rej_total; s_tosnap.rx_total = s_drvf.rx_total;
    s_tosnap.acc_total = s_drvf.acc_move + s_drvf.acc_stop;
    s_tosnap.frozen = 1U;
}
void CAN_Protocol_FreezeTimeoutEvidence(uint32_t loop_tick_ms) { tosnap_freeze(loop_tick_ms, 2U); }

CAN_Status_t CAN_Protocol_Init(void)
{
    s_link_state          = CAN_LINK_DISCONNECTED;
    s_fault_flags         = CAN_FAULT_FLAG_NONE;

    s_last_rx_tick        = 0U;
    s_last_cmd_tick       = 0U;
    s_cmd_tick_valid      = false;
    s_last_heartbeat_tick = 0U;
    s_telemetry_tx_attempt_count = 0U;
    s_telemetry_tx_success_count = 0U;
    s_telemetry_tx_failure_count = 0U;
    s_first_rx_tick = s_first_rx_std_id = 0U;
    s_first_telemetry_tx_tick = s_first_telemetry_tx_std_id = 0U;
    s_first_rx_seen = s_first_telemetry_tx_seen = 0U;
    s_can_notification_status = UINT32_MAX;
    s_can_start_status = UINT32_MAX;
    s_heartbeat_rx_count = 0U;
    s_rx_activity_count = 0U;
    s_rx_error_count = 0U;
    s_rx_overrun_count = 0U;
    s_disarm_command_rx_count = 0U;
    s_bus_off_count = 0U;
    s_error_callback_count = 0U;
    s_bus_off_active = false;
    s_first_bus_fault_seen = 0U;
    s_first_bus_fault_reason = CAN_BUS_FAULT_NONE;
    s_first_bus_fault_tx_id = 0U;
    s_first_bus_fault_tick = 0U;
    s_first_bus_fault_hal = 0U;
    s_first_bus_fault_esr = 0U;
    s_bus_fault_event_count = 0U;
    s_last_bus_fault_tick = 0U;
    s_last_bus_fault_hal = 0U;
    s_last_bus_fault_esr = 0U;
    s_last_bus_fault_tx_id = 0U;
    s_last_bus_fault_reason = CAN_BUS_FAULT_NONE;

    s_last_tel_drive_tick = 0U;
    s_last_tel_odom_tick  = 0U;
    s_last_tel_sys_tick   = 0U;
    s_tel_rolling_counter = 0U;
    s_rx_sequence_initialized = false;
    /* Forensic evidence belongs to one protocol session; Init (boot) starts it clean. Invalidate/Disarm never touch it. */
    memset((void *)&s_drvf, 0, sizeof(s_drvf));
    memset((void *)&s_tosnap, 0, sizeof(s_tosnap));

    /* Initialize command caches and request flags */
    memset((void *)&s_drive_cmd, 0, sizeof(s_drive_cmd));
    memset((void *)&s_distance_cmd, 0, sizeof(s_distance_cmd));
    memset((void *)&s_distance_lease, 0, sizeof(s_distance_lease));
    memset((void *)&s_distance_cancel, 0, sizeof(s_distance_cancel));
    memset((void *)&s_estop_cmd, 0, sizeof(s_estop_cmd));

    s_arm_requested         = false;
    s_disarm_requested      = false;
    s_clear_fault_requested = false;

    /* Configure hardware filter bank */
    if (CAN_ConfigureFilter() != CAN_STATUS_OK)
    {
        CAN_RecordFirstBusFault(CAN_BUS_FAULT_FILTER_CONFIG, HAL_CAN_GetError(&hcan1), 0U);
        return CAN_STATUS_ERROR;
    }

    return CAN_STATUS_OK;
}

CAN_Status_t CAN_Protocol_Start(void)
{
    /* Enable RX FIFO0 message pending and error/bus-off interrupt notifications */
    uint32_t interrupts = CAN_IT_RX_FIFO0_MSG_PENDING |
                          CAN_IT_RX_FIFO0_OVERRUN |
                          CAN_IT_ERROR |
                          CAN_IT_BUSOFF |
                          CAN_IT_LAST_ERROR_CODE;

    uint32_t status = (uint32_t)HAL_CAN_ActivateNotification(&hcan1, interrupts);
    s_can_notification_status = status;
    if (status != HAL_OK)
    {
        CAN_RecordFirstBusFault(CAN_BUS_FAULT_NOTIFICATION_START, HAL_CAN_GetError(&hcan1), 0U);
        return CAN_STATUS_ERROR;
    }

    /* Start bxCAN peripheral */
    status = (uint32_t)HAL_CAN_Start(&hcan1);
    s_can_start_status = status;
    if (status != HAL_OK)
    {
        CAN_RecordFirstBusFault(CAN_BUS_FAULT_HAL_START, HAL_CAN_GetError(&hcan1), 0U);
        return CAN_STATUS_ERROR;
    }

    return CAN_STATUS_OK;
}

CAN_Status_t CAN_Protocol_Process(uint32_t current_tick_ms)
{
    /* 1. Check physical hardware bus-off state */
    if ((hcan1.Instance->ESR & CAN_ESR_BOFF) != 0U)
    {
        if (!s_bus_off_active)
        {
            ++s_bus_off_count;
            s_bus_off_active = true;
            CAN_RecordFirstBusFault(CAN_BUS_FAULT_BUS_OFF, HAL_CAN_GetError(&hcan1), 0U);
        }
        s_link_state = CAN_LINK_BUS_OFF;
        s_drive_cmd.is_fresh = false;
        s_drive_cmd.direction = 0U;
        s_drive_cmd.speed_duty = 0U;
        s_drive_cmd.bench_begin = false;
        s_drive_cmd.velocity_v2 = false;
        s_drive_cmd.velocity_begin = false;
        s_drive_cmd.speed_mode = CAN_DRIVE_MODE_PWM;
        s_drive_cmd.target_cmps = 0U;
        return CAN_STATUS_OK;
    }

    s_bus_off_active = false;

    /* ESR is the live bus-off state; HAL ErrorCode is a historical sticky flag.
     * ABOM recovery must not resurrect a cached command or auto-arm. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_link_state == CAN_LINK_BUS_OFF) {
        s_drive_cmd.is_fresh = false;
        s_drive_cmd.direction = 0U;
        s_drive_cmd.speed_duty = 0U;
        s_drive_cmd.bench_begin = false;
        s_drive_cmd.velocity_v2 = false;
        s_drive_cmd.velocity_begin = false;
        s_drive_cmd.speed_mode = CAN_DRIVE_MODE_PWM;
        s_drive_cmd.target_cmps = 0U;
        s_link_state = CAN_LINK_DISCONNECTED;
    }

    /* The RX callback updates timestamp and link state in interrupt context.
     * Sample them under the same short critical section and use a fresh tick:
     * otherwise an RX IRQ between reading the old timestamp and writing TIMEOUT
     * can be overwritten, producing a spurious link fault (and UINT32_MAX age
     * when the caller's loop tick predates the just-received frame). */
    const uint32_t rx_activity_count = s_rx_activity_count;
    const uint32_t last_rx_tick = s_last_rx_tick;
    const uint32_t link_now_ms = HAL_GetTick();
    if (rx_activity_count == 0U)
    {
        s_link_state = CAN_LINK_DISCONNECTED;
        s_drive_cmd.is_fresh = false;
        s_drive_cmd.direction = 0U;
        s_drive_cmd.speed_duty = 0U;
        s_drive_cmd.bench_begin = false;
        s_drive_cmd.velocity_v2 = false;
        s_drive_cmd.velocity_begin = false;
        s_drive_cmd.speed_mode = CAN_DRIVE_MODE_PWM;
        s_drive_cmd.target_cmps = 0U;
    }
    else if ((uint32_t)(link_now_ms - last_rx_tick) > CAN_HEARTBEAT_TIMEOUT_MS)
    {
        s_link_state = CAN_LINK_TIMEOUT;
        s_drive_cmd.is_fresh = false;
        s_drive_cmd.direction = 0U;
        s_drive_cmd.speed_duty = 0U;
        s_drive_cmd.bench_begin = false;
        s_drive_cmd.velocity_v2 = false;
        s_drive_cmd.velocity_begin = false;
        s_drive_cmd.speed_mode = CAN_DRIVE_MODE_PWM;
        s_drive_cmd.target_cmps = 0U;
    }
    __set_PRIMASK(primask);

    /* 3. Check Drive Command Watchdog Timeout (200 ms).
     * The caller's current_tick_ms was sampled at the top of the main loop and can be OLDER than a timestamp
     * the RX ISR wrote since. (current_tick_ms - s_last_cmd_tick) then wraps to ~UINT32_MAX and a valid,
     * just-received command was declared expired (T9). The decision therefore uses a tick sampled INSIDE the
     * same short critical section that reads the timestamp and commits the outcome, so the RX ISR cannot
     * accept a command between decision and commit (a newly accepted command can never be invalidated by an
     * obsolete decision). Threshold (200 ms) and strict '>' are unchanged; uint32 wrap arithmetic is preserved.
     * PRIMASK is saved/restored, never blindly re-enabled. No I/O or formatting inside the section. */
    {
        const uint32_t wd_primask = __get_PRIMASK();
        __disable_irq();
        const bool     cmd_valid = s_cmd_tick_valid;
        const uint32_t cmd_tick  = s_last_cmd_tick;
        const uint32_t wd_now    = HAL_GetTick();
        if (cmd_valid)
        {
            const uint32_t age = wd_now - cmd_tick;           /* coherent: wd_now taken after cmd_tick latched under mask */
            if ((int32_t)(current_tick_ms - cmd_tick) < 0)    /* observational: legacy loop-tick age would have wrapped */
            {
                ++s_drvf.legacy_race_prevented;
                s_drvf.race_loop_tick = current_tick_ms; s_drvf.race_wd_tick = wd_now;
                s_drvf.race_last_cmd_tick = cmd_tick;
                s_drvf.race_legacy_age = current_tick_ms - cmd_tick; s_drvf.race_corrected_age = age;
            }
            if (age > CAN_COMMAND_TIMEOUT_MS)
            {
                tosnap_freeze(wd_now, 1U);
                s_fault_flags |= CAN_FAULT_FLAG_CMD_TIMEOUT;
                s_drive_cmd.is_fresh = false;
                s_drive_cmd.direction = 0U;
                s_drive_cmd.speed_duty = 0U;
                s_drive_cmd.bench_begin = false;
                s_drive_cmd.velocity_v2 = false;
                s_drive_cmd.velocity_begin = false;
                s_drive_cmd.speed_mode = CAN_DRIVE_MODE_PWM;
                s_drive_cmd.target_cmps = 0U;
            }
        }
        else
        {
            s_drive_cmd.is_fresh = false;
        }
        __set_PRIMASK(wd_primask);
    }

    /* 4. Dispatch periodic telemetry frames */
    CAN_Protocol_SendTelemetry(current_tick_ms);

    return CAN_STATUS_OK;
}

CAN_Status_t CAN_Protocol_SendTelemetry(uint32_t current_tick_ms)
{
    uint8_t payload[8];

    /* Startup peer synchronization: do not transmit periodic telemetry frames before
     * receiving the first valid CAN frame (e.g. ESP32 0x110 heartbeat). Avoids un-ACKed
     * cold-boot transmissions that latch CAN fault 0x06 when STM32 boots before ESP32. */
    if (s_first_rx_seen == 0U)
    {
        return CAN_STATUS_OK;
    }

    /* A. Frame 0x200 (TEL_DRIVE_STATUS) - 20 Hz (every 50 ms) */
    if ((current_tick_ms - s_last_tel_drive_tick) >= CAN_TEL_DRIVE_PERIOD_MS)
    {
        s_last_tel_drive_tick = current_tick_ms;

        /* Gather actual feedback via public APIs */
        int16_t wheel_speed_mms = (int16_t)(Encoder_GetWheelSpeed() * 1000.0f);
        int16_t motor_rpm       = (int16_t)Encoder_GetRPM();
        int16_t steer_ddeg      = (int16_t)(Servo_GetAngle() * 10.0f);
        uint8_t active_duty     = Motor_GetCurrentDuty();
        uint8_t active_dir      = (uint8_t)Motor_GetCurrentDirection();

        /* Pack Little-Endian */
        payload[0] = (uint8_t)(wheel_speed_mms & 0xFF);
        payload[1] = (uint8_t)((wheel_speed_mms >> 8) & 0xFF);
        payload[2] = (uint8_t)(motor_rpm & 0xFF);
        payload[3] = (uint8_t)((motor_rpm >> 8) & 0xFF);
        payload[4] = (uint8_t)(steer_ddeg & 0xFF);
        payload[5] = (uint8_t)((steer_ddeg >> 8) & 0xFF);
        payload[6] = active_duty;
        payload[7] = active_dir;

        CAN_SendFrame(CAN_ID_TEL_DRIVE_STATUS, 8U, payload);
    }

    /* B. Frame 0x201 (TEL_ODOMETRY) - 10 Hz (every 100 ms) */
    if ((current_tick_ms - s_last_tel_odom_tick) >= CAN_TEL_ODOM_PERIOD_MS)
    {
        s_last_tel_odom_tick = current_tick_ms;

        int32_t total_dist_mm   = Vehicle_GetSessionDistanceMm();
        int16_t encoder_delta   = (int16_t)Encoder_GetDeltaCount();
        uint8_t is_stationary   = Encoder_IsStationary();
        /* Honest Telemetry: Uncalibrated (0x00) until physical bench calibration */
        uint8_t calib_status    = 0x00U;
        /* bit0 = encoder calibrated (still 0). bit1 = CMD_DRIVE VELOCITY mode (DLC=8) supported. Old ESP32/Web only test bit0. */
        calib_status |= CAN_TEL_CAP_VELOCITY_MODE | VELOCITY_CAP_WIDE;
#ifdef SPEED_CTRL_ENGINEERING
        calib_status |= VELOCITY_CAP_ENGINEERING;
#endif
#ifdef SPEED_CTRL_APP_COMMISSIONING
        calib_status |= CAN_TEL_CAP_APP_BENCH | CAN_TEL_CAP_BENCH_BEGIN;
#endif
        if (SpeedController_IsEnabled()) calib_status |= CAN_TEL_CAP_VELOCITY_READY;
        else if (SpeedController_IsNominalBounded()) calib_status |= VELOCITY_CAP_NOMINAL_BOUNDED;
        {
            const SpeedController_State_t vs = SpeedController_GetOutput().state;
            if (vs == SPEED_STATE_RUNNING)   calib_status |= CAN_TEL_VEL_RUNNING;
            if (vs == SPEED_STATE_INHIBITED) calib_status |= CAN_TEL_VEL_INHIBITED;
        }

        payload[0] = (uint8_t)(total_dist_mm & 0xFF);
        payload[1] = (uint8_t)((total_dist_mm >> 8) & 0xFF);
        payload[2] = (uint8_t)((total_dist_mm >> 16) & 0xFF);
        payload[3] = (uint8_t)((total_dist_mm >> 24) & 0xFF);
        payload[4] = (uint8_t)(encoder_delta & 0xFF);
        payload[5] = (uint8_t)((encoder_delta >> 8) & 0xFF);
        payload[6] = is_stationary;
        payload[7] = calib_status;

        CAN_SendFrame(CAN_ID_TEL_ODOMETRY, 8U, payload);
    }

    /* C. Frame 0x202 (TEL_SYSTEM_STATUS) - 10 Hz (every 100 ms) */
    if ((current_tick_ms - s_last_tel_sys_tick) >= CAN_TEL_SYSTEM_PERIOD_MS)
    {
        s_last_tel_sys_tick = current_tick_ms;

        uint8_t motor_st = (uint8_t)Motor_GetState();
        uint8_t servo_st = (uint8_t)Servo_GetState();
        uint8_t link_st  = (uint8_t)s_link_state;
        uint8_t faults = CAN_Protocol_GetPublishedFaultFlags();
        /* Honest Telemetry: 0 mV represents unmeasured / no ADC hardware installed */
        uint16_t batt_mv = CAN_BATT_VOLTAGE_UNMEASURED;

        s_tel_rolling_counter++;

        payload[0] = motor_st;
        payload[1] = servo_st;
        payload[2] = link_st;
        payload[3] = faults;
        payload[4] = (uint8_t)(batt_mv & 0xFF);
        payload[5] = (uint8_t)((batt_mv >> 8) & 0xFF);
        payload[6] = s_tel_rolling_counter;
        payload[7] = 0x80U | (uint8_t)Vehicle_GetState(); /* v1 extension: explicit FSM state (unchanged: old ESP32 validates (b7 & 0xF8)==0x80) */

        CAN_SendFrame(CAN_ID_TEL_SYSTEM_STATUS, 8U, payload);
    }

    return CAN_STATUS_OK;
}

CAN_LinkState_t CAN_Protocol_GetLinkState(void)
{
    return s_link_state;
}

void CAN_Protocol_GetDiagnostics(uint32_t now_ms, CAN_ProtocolDiagnostics_t *out)
{
    if (out == NULL) return;
    (void)now_ms;
    /* Keep count/timestamp pairs coherent with the RX ISR. Use a tick sampled
     * in this critical section, rather than a loop-entry tick that can be older
     * than a frame received later in that same loop iteration. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t heartbeat_rx_count = s_heartbeat_rx_count;
    const uint32_t last_heartbeat_tick = s_last_heartbeat_tick;
    const uint32_t rx_activity_count = s_rx_activity_count;
    const uint32_t last_rx_activity_tick = s_last_rx_tick;
    const bool     cmd_valid = s_cmd_tick_valid;
    const uint32_t cmd_tick = s_last_cmd_tick;
    const uint32_t diagnostic_now_ms = HAL_GetTick();
    __set_PRIMASK(primask);

    out->heartbeat_rx_count = heartbeat_rx_count;
    out->last_heartbeat_tick_ms = last_heartbeat_tick;
    out->heartbeat_seen = heartbeat_rx_count != 0U;
    out->heartbeat_age_ms = out->heartbeat_seen ? diagnostic_now_ms - last_heartbeat_tick : UINT32_MAX;
    out->rx_activity_count = rx_activity_count;
    out->last_rx_activity_tick_ms = last_rx_activity_tick;
    out->rx_activity_age_ms = rx_activity_count != 0U ? diagnostic_now_ms - last_rx_activity_tick : UINT32_MAX;
    out->rx_error_count = s_rx_error_count;
    out->rx_overrun_count = s_rx_overrun_count;
    out->drive_command_valid = cmd_valid ? 1U : 0U;
    out->drive_command_age_ms = cmd_valid ? (diagnostic_now_ms - cmd_tick) : UINT32_MAX;
    out->disarm_command_rx_count = s_disarm_command_rx_count;
    out->bus_off_count = s_bus_off_count;
    out->error_callback_count = s_error_callback_count;
    out->telemetry_tx_attempt_count = s_telemetry_tx_attempt_count;
    out->telemetry_tx_success_count = s_telemetry_tx_success_count;
    out->telemetry_tx_failure_count = s_telemetry_tx_failure_count;
    out->first_rx_tick_ms = s_first_rx_tick;
    out->first_rx_std_id = s_first_rx_std_id;
    out->first_telemetry_tx_tick_ms = s_first_telemetry_tx_tick;
    out->first_telemetry_tx_std_id = s_first_telemetry_tx_std_id;
    out->can_notification_status = s_can_notification_status;
    out->can_start_status = s_can_start_status;
    out->can_esr = hcan1.Instance->ESR;
    out->hal_error_code = HAL_CAN_GetError(&hcan1);
    out->first_bus_fault_seen = s_first_bus_fault_seen;
    out->first_bus_fault_reason = s_first_bus_fault_reason;
    out->first_bus_fault_tx_id = s_first_bus_fault_tx_id;
    out->first_bus_fault_tick_ms = s_first_bus_fault_tick;
    out->first_bus_fault_hal_error = s_first_bus_fault_hal;
    out->first_bus_fault_esr = s_first_bus_fault_esr;
    out->bus_fault_event_count = s_bus_fault_event_count;
    out->last_bus_fault_tick_ms = s_last_bus_fault_tick;
    out->last_bus_fault_hal_error = s_last_bus_fault_hal;
    out->last_bus_fault_esr = s_last_bus_fault_esr;
    out->last_bus_fault_tx_id = s_last_bus_fault_tx_id;
    out->last_bus_fault_reason = s_last_bus_fault_reason;
    out->link_state = (uint8_t)s_link_state;
    out->protocol_fault_flags = s_fault_flags;
    out->safety_fault_flags = Safety_GetFaultFlags();
    out->published_fault_flags = CAN_Protocol_GetPublishedFaultFlags();
    out->bus_error_latched = (s_fault_flags & CAN_FAULT_FLAG_BUS_ERROR) != 0U;
}

uint8_t CAN_Protocol_GetPublishedFaultFlags(void)
{
    const uint8_t safety = Safety_GetFaultFlags();
    uint8_t faults = s_fault_flags & (CAN_FAULT_FLAG_ESTOP | CAN_FAULT_FLAG_CMD_TIMEOUT | CAN_FAULT_FLAG_BUS_ERROR);
    if (safety & SAFETY_FAULT_ESTOP) faults |= 1U << 0;
    if (safety & SAFETY_FAULT_CMD_TIMEOUT) faults |= 1U << 1;
    if (safety & (SAFETY_FAULT_BUS_OFF | SAFETY_FAULT_HEARTBEAT_TIMEOUT)) faults |= 1U << 2;
    if (safety & SAFETY_FAULT_MOTOR_ERROR) faults |= 1U << 3;
    if (safety & SAFETY_FAULT_SERVO_ERROR) faults |= 1U << 4;
    if (safety & SAFETY_FAULT_ENCODER_STALE) faults |= 1U << 5;
    return faults;
}

bool CAN_Protocol_IsCommandFresh(void)
{
    return (s_link_state == CAN_LINK_CONNECTED && s_drive_cmd.is_fresh);
}

CAN_Status_t CAN_Protocol_GetLatestCommand(CAN_DriveCommand_t *out_cmd)
{
    if (out_cmd == NULL)
    {
        return CAN_STATUS_INVALID_PARAM;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out_cmd = s_drive_cmd;
    __set_PRIMASK(primask);

    return CAN_STATUS_OK;
}

void CAN_Protocol_InvalidateDriveCommand(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_drive_cmd.is_fresh = false;
    s_drive_cmd.direction = 0U;
    s_drive_cmd.speed_duty = 0U;
    s_drive_cmd.bench_begin = false;
    s_drive_cmd.velocity_v2 = false;
    s_drive_cmd.velocity_begin = false;
    s_drive_cmd.speed_mode = CAN_DRIVE_MODE_PWM;
    s_drive_cmd.target_cmps = 0U;
    s_last_cmd_tick = 0U;
    s_cmd_tick_valid = false;
    s_rx_sequence_initialized = false;
    __set_PRIMASK(primask);
}

CAN_Status_t CAN_Protocol_GetEStopStatus(CAN_EStopCommand_t *out_estop)
{
    if (out_estop == NULL)
    {
        return CAN_STATUS_INVALID_PARAM;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out_estop = s_estop_cmd;
    __set_PRIMASK(primask);

    return CAN_STATUS_OK;
}

uint8_t CAN_Protocol_GetFaultFlags(void)
{
    return s_fault_flags;
}

void CAN_Protocol_ClearFaultFlags(void)
{
    s_fault_flags = CAN_FAULT_FLAG_NONE;
}

bool CAN_Protocol_IsArmRequested(void)
{
    return s_arm_requested;
}

void CAN_Protocol_ClearArmRequest(void)
{
    s_arm_requested = false;
}

bool CAN_Protocol_IsDisarmRequested(void)
{
    return s_disarm_requested;
}

void CAN_Protocol_ClearDisarmRequest(void)
{
    s_disarm_requested = false;
}

bool CAN_Protocol_IsClearFaultRequested(void)
{
    return s_clear_fault_requested;
}

void CAN_Protocol_ClearFaultRequest(void)
{
    s_clear_fault_requested = false;
}

void CAN_Protocol_ClearEStop(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_estop_cmd.is_active = false;
    s_fault_flags &= ~CAN_FAULT_FLAG_ESTOP;
    __set_PRIMASK(primask);
}

bool CAN_Protocol_IsDistanceCommandFresh(void)
{
    return s_distance_cmd.is_fresh;
}

void CAN_Protocol_ClearDistanceCommand(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_distance_cmd.is_fresh = false;
    __set_PRIMASK(primask);
}

bool CAN_Protocol_TakeDistanceCommand(CAN_DistanceCommand_t *out_command)
{
    if (out_command == NULL) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool fresh = s_distance_cmd.is_fresh;
    if (fresh) {
        out_command->distance_mm = s_distance_cmd.distance_mm;
        out_command->cruise_speed_mms = s_distance_cmd.cruise_speed_mms;
        out_command->target_duty_pct = s_distance_cmd.target_duty_pct;
        out_command->control_mode = s_distance_cmd.control_mode;
        out_command->direction = s_distance_cmd.direction;
        out_command->sequence_num = s_distance_cmd.sequence_num;
        out_command->has_sequence = s_distance_cmd.has_sequence;
        out_command->rx_timestamp_ms = s_distance_cmd.rx_timestamp_ms;
        out_command->is_fresh = true;
        s_distance_cmd.is_fresh = false;
    }
    __set_PRIMASK(primask);
    return fresh;
}

void CAN_Protocol_GetDistanceLease(CAN_DistanceLease_t *out_lease)
{
    if (out_lease == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    out_lease->command_sequence = s_distance_lease.command_sequence;
    out_lease->lease_counter = s_distance_lease.lease_counter;
    out_lease->steer_ddeg = s_distance_lease.steer_ddeg;
    out_lease->has_steer = s_distance_lease.has_steer;
    out_lease->speed_mode = s_distance_lease.speed_mode;
    out_lease->speed_or_duty = s_distance_lease.speed_or_duty;
    out_lease->speed_req_id = s_distance_lease.speed_req_id;
    out_lease->has_speed_update = s_distance_lease.has_speed_update;
    out_lease->rx_timestamp_ms = s_distance_lease.rx_timestamp_ms;
    out_lease->is_fresh = s_distance_lease.is_fresh;
    __set_PRIMASK(primask);
}

bool CAN_Protocol_TakeDistanceCancel(CAN_DistanceCancel_t *out_cancel)
{
    if (out_cancel == NULL) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool fresh = s_distance_cancel.is_fresh;
    if (fresh) {
        out_cancel->command_sequence = s_distance_cancel.command_sequence;
        out_cancel->rx_timestamp_ms = s_distance_cancel.rx_timestamp_ms;
        out_cancel->is_fresh = true;
        s_distance_cancel.is_fresh = false;
    }
    __set_PRIMASK(primask);
    return fresh;
}

CAN_Status_t CAN_Protocol_SendDistanceStatus(uint8_t command_sequence,
                                             CAN_DistanceStatusState_t state,
                                             uint8_t reason,
                                             uint16_t progress_permille,
                                             int16_t measured_speed_mms)
{
    uint8_t payload[8];
    payload[0] = command_sequence;
    payload[1] = (uint8_t)state;
    payload[2] = reason;
    payload[3] = (uint8_t)(progress_permille & 0xFFU);
    payload[4] = (uint8_t)(progress_permille >> 8U);
    payload[5] = (uint8_t)((uint16_t)measured_speed_mms & 0xFFU);
    payload[6] = (uint8_t)(((uint16_t)measured_speed_mms >> 8U) & 0xFFU);
    payload[7] = 0U;
    return CAN_SendFrame(CAN_ID_TEL_DISTANCE_STATUS, 8U, payload);
}

CAN_Status_t CAN_Protocol_SendDistanceSpeedAck(uint8_t command_sequence,
                                               uint8_t speed_req_id,
                                               uint8_t result,
                                               bool cutoff_latched,
                                               uint8_t reject_reason,
                                               uint8_t active_mode,
                                               uint16_t active_target)
{
    uint8_t payload[8];
    payload[0] = command_sequence;
    payload[1] = speed_req_id;
    payload[2] = (uint8_t)((result & 0x03U) | (cutoff_latched ? CAN_SPEED_ACK_CUTOFF_BIT : 0U));
    payload[3] = reject_reason;
    payload[4] = active_mode;
    payload[5] = (uint8_t)(active_target & 0xFFU);
    payload[6] = (uint8_t)((active_target >> 8U) & 0xFFU);
    payload[7] = 0U;
    return CAN_SendFrame(CAN_ID_TEL_DISTANCE_SPEED_ACK, 8U, payload);
}

/* ========================================================================== */
/* STM32 HAL CAN Interrupt Callbacks                                          */
/* ========================================================================== */

/**
  * @brief  Rx FIFO 0 message pending callback.
  *         Executes in interrupt context: strictly validates payload, copies data
  *         to internal command caches, and updates timestamps without blocking.
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1)
    {
        return;
    }

    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
    {
        ++s_rx_error_count;
        s_fault_flags |= CAN_FAULT_FLAG_RX_OVERRUN;
        return;
    }

    /* Strict protocol enforcement: accept ONLY Standard 11-Bit Data frames */
    if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA)
    {
        return;
    }

    uint32_t now = HAL_GetTick();
    if (s_first_rx_seen == 0U)
    {
        s_first_rx_tick = now;
        s_first_rx_std_id = rx_header.StdId;
        s_first_rx_seen = 1U;
    }
    s_last_rx_tick = now;
    ++s_rx_activity_count;

    switch (rx_header.StdId)
    {
        case CAN_ID_CMD_EMERGENCY_STOP:
        {
            if (rx_header.DLC == 2U)
            {
                s_estop_cmd.action_code    = rx_data[0];
                s_estop_cmd.sequence_num   = rx_data[1];
                s_estop_cmd.rx_timestamp_ms = now;
                s_estop_cmd.is_active      = true;

                s_fault_flags |= CAN_FAULT_FLAG_ESTOP;
                s_drive_cmd.is_fresh = false;
            }
            break;
        }

        case CAN_ID_CMD_DRIVE:
        {
            ++s_drvf.rx_total; s_drvf.last_rx_tick = now; s_drvf.last_rx_seq = rx_data[4];
            if (rx_header.DLC == 6U) ++s_drvf.dlc6; else if (rx_header.DLC == 8U) ++s_drvf.dlc8;
            if (rx_header.DLC != 6U && rx_header.DLC != 8U) { ++s_drvf.rej_dlc; drvf_reject(CAN_DRV_REJ_DLC, now, rx_data[4], 0U, rx_data[0], (uint8_t)rx_header.DLC, 0U); }
            if (rx_header.DLC == 6U || rx_header.DLC == 8U)
            {
                uint8_t dir   = rx_data[0];
                uint8_t duty  = rx_data[1];
                int16_t steer = (int16_t)((uint16_t)rx_data[2] | ((uint16_t)rx_data[3] << 8U));
                uint8_t mode  = CAN_DRIVE_MODE_PWM;
                uint16_t cmps = 0U;
                bool    ext_ok = true;
                bool    bench_begin = false, velocity_v2 = false, velocity_begin = false;
                if (rx_header.DLC == 8U)
                {
                    mode = rx_data[6];
                    cmps = rx_data[7];
                    if (mode == VELOCITY_MODE_WIDE) {
                        velocity_v2 = true;
                        velocity_begin = (rx_data[5] & VELOCITY_WIDE_BEGIN_BIT) != 0U;
                        cmps = VelocityWide_Decode(rx_data[5], rx_data[7]);
                        mode = CAN_DRIVE_MODE_VELOCITY;
                        ext_ok = cmps >= VELOCITY_WIRE_MIN_CMPS && cmps <= VELOCITY_WIRE_MAX_CMPS &&
                            (dir == 1U || dir == 2U) && duty > 0U;
                    } else {
                        ext_ok = (mode == CAN_DRIVE_MODE_PWM && cmps == 0U) ||
                            (mode == CAN_DRIVE_MODE_VELOCITY && cmps >= CAN_DRIVE_VEL_MIN_CMPS &&
                             cmps <= CAN_DRIVE_VEL_MAX_CMPS && (dir == 1U || dir == 2U) && duty > 0U);
                    }
#ifdef SPEED_CTRL_APP_COMMISSIONING
                    bench_begin = mode == CAN_DRIVE_MODE_APP_BENCH && rx_data[5] == CAN_DRIVE_BENCH_BEGIN;
                    ext_ok = ext_ok || (mode == CAN_DRIVE_MODE_APP_BENCH && dir == 2U && duty == 30U && cmps >= 30U && cmps <= 75U);
#endif
                }

                /* Validate parameters */
                if (dir <= 3U && duty <= 100U && (rx_data[5] == 0U || bench_begin || velocity_v2) && ext_ok)
                {
                    uint8_t seq = rx_data[4];
                    uint8_t delta = (uint8_t)(seq - s_rx_sequence);
                    bool sequence_ok = !s_rx_sequence_initialized || (delta > 0U && delta < 128U);
                    /* STOP always takes precedence; invalid moving frames do not refresh time. */
                    if (!sequence_ok && dir != 0U)
                    {
                        if (delta == 0U) ++s_drvf.rej_seq_dup; else ++s_drvf.rej_seq_stale;
                        drvf_reject(delta == 0U ? CAN_DRV_REJ_SEQ_DUP : CAN_DRV_REJ_SEQ_STALE, now, seq, delta, dir, (uint8_t)rx_header.DLC, mode);
                        break;
                    }
                    if (sequence_ok) { s_rx_sequence = seq; s_rx_sequence_initialized = true; }
                    /* Clamp steering angle to +/-45.0 deg (-450 to +450) */
                    if (steer < -450)
                    {
                        steer = -450;
                    }
                    else if (steer > 450)
                    {
                        steer = 450;
                    }

                    s_drive_cmd.direction        = dir;
                    s_drive_cmd.speed_duty       = duty;
                    s_drive_cmd.steer_angle_ddeg = steer;
                    s_drive_cmd.sequence_num     = rx_data[4];
                    s_drive_cmd.speed_mode       = mode;
                    s_drive_cmd.bench_begin      = bench_begin;
                    s_drive_cmd.velocity_v2      = velocity_v2;
                    s_drive_cmd.velocity_begin   = velocity_begin;
                    s_drive_cmd.target_cmps      = cmps;
                    s_drive_cmd.rx_timestamp_ms  = now;

                    /* Mark fresh only if E-Stop is not asserted */
                    if (!s_estop_cmd.is_active)
                    {
                        s_drive_cmd.is_fresh = true;
                    }

                    s_last_cmd_tick = now;
                    s_cmd_tick_valid = true;
                    s_link_state    = CAN_LINK_CONNECTED;
                    s_fault_flags  &= ~CAN_FAULT_FLAG_CMD_TIMEOUT;
                    s_drvf.last_acc_tick = now; s_drvf.last_acc_seq = seq;
                    if (dir == 0U) { ++s_drvf.acc_stop; s_drvf.last_stop_tick = now; } else ++s_drvf.acc_move;
                }
                else
                {
                    ++s_drvf.rej_payload;
                    if (!ext_ok && (dir <= 3U && duty <= 100U && rx_data[5] == 0U)) ++s_drvf.rej_mode_ext;
                    drvf_reject(ext_ok ? CAN_DRV_REJ_PAYLOAD : CAN_DRV_REJ_MODE_EXT, now, rx_data[4], 0U, dir, (uint8_t)rx_header.DLC, mode);
                }
            }
            break;
        }

        case CAN_ID_CMD_DISTANCE:
        {
            if (rx_header.DLC == 7U || rx_header.DLC == 8U)
            {
                int32_t dist  = (int32_t)((uint32_t)rx_data[0] |
                                         ((uint32_t)rx_data[1] << 8U) |
                                         ((uint32_t)rx_data[2] << 16U) |
                                         ((uint32_t)rx_data[3] << 24U));
                int16_t val   = (int16_t)((uint16_t)rx_data[4] | ((uint16_t)rx_data[5] << 8U));
                uint8_t raw_dir = rx_data[6];
                uint8_t mode  = (raw_dir & CAN_DISTANCE_DIR_PWM_FLAG) ? CAN_DISTANCE_MODE_PWM : CAN_DISTANCE_MODE_VELOCITY;
                uint8_t dir   = (uint8_t)(raw_dir & (uint8_t)~CAN_DISTANCE_DIR_PWM_FLAG);

                s_distance_cmd.distance_mm      = dist;
                s_distance_cmd.control_mode     = mode;
                s_distance_cmd.cruise_speed_mms = (mode == CAN_DISTANCE_MODE_VELOCITY) ? val : 0;
                s_distance_cmd.target_duty_pct  = (mode == CAN_DISTANCE_MODE_PWM && val >= 0 && val <= 100) ? (uint8_t)val : 0U;
                s_distance_cmd.direction        = dir;
                s_distance_cmd.has_sequence     = rx_header.DLC == 8U;
                s_distance_cmd.sequence_num     = rx_header.DLC == 8U ? rx_data[7] : 0U;
                s_distance_cmd.rx_timestamp_ms  = now;
                s_distance_cmd.is_fresh         = true;
            }
            break;
        }

        case CAN_ID_CMD_DISTANCE_LEASE:
        {
            if (rx_header.DLC == 2U || rx_header.DLC == 4U || rx_header.DLC == 7U || rx_header.DLC == 8U)
            {
                s_distance_lease.command_sequence = rx_data[0];
                s_distance_lease.lease_counter = rx_data[1];
                if (rx_header.DLC >= 4U)
                {
                    int16_t steer = (int16_t)((uint16_t)rx_data[2] | ((uint16_t)rx_data[3] << 8U));
                    if (steer < -450) steer = -450;
                    else if (steer > 450) steer = 450;
                    s_distance_lease.steer_ddeg = steer;
                    s_distance_lease.has_steer = true;
                }
                else
                {
                    s_distance_lease.has_steer = false;
                }
                if (rx_header.DLC >= 7U && rx_data[4] != CAN_LEASE_SPEED_NONE)
                {
                    s_distance_lease.speed_mode = rx_data[4];
                    s_distance_lease.speed_or_duty = (uint16_t)((uint16_t)rx_data[5] | ((uint16_t)rx_data[6] << 8U));
                    s_distance_lease.speed_req_id = (rx_header.DLC == 8U) ? rx_data[7] : 0U;
                    s_distance_lease.has_speed_update = true;
                }
                else
                {
                    s_distance_lease.speed_mode = CAN_LEASE_SPEED_NONE;
                    s_distance_lease.speed_or_duty = 0U;
                    s_distance_lease.speed_req_id = 0U;
                    s_distance_lease.has_speed_update = false;
                }
                s_distance_lease.rx_timestamp_ms = now;
                s_distance_lease.is_fresh = true;
            }
            break;
        }

        case CAN_ID_CMD_DISTANCE_CANCEL:
        {
            if (rx_header.DLC == 1U)
            {
                s_distance_cancel.command_sequence = rx_data[0];
                s_distance_cancel.rx_timestamp_ms = now;
                s_distance_cancel.is_fresh = true;
            }
            break;
        }

        case CAN_ID_CMD_SYSTEM:
        {
            if (rx_header.DLC == 3U)
            {
                uint8_t subcmd = rx_data[0];
                uint16_t key   = (uint16_t)rx_data[1] | ((uint16_t)rx_data[2] << 8U);

                /* Require valid security key 0x55AA */
                if (key == CAN_SECURITY_KEY_SYSTEM)
                {
                    if (subcmd == SYS_CMD_CLEAR_FAULT)
                    {
                        s_clear_fault_requested = true;
                    }
                    else if (subcmd == SYS_CMD_ARM)
                    {
                        s_arm_requested = true;
                    }
                    else if (subcmd == SYS_CMD_DISARM)
                    {
                        ++s_disarm_command_rx_count;
                        s_disarm_requested = true;
                    }
                }
            }
            break;
        }

        case CAN_ID_CMD_HEARTBEAT:
        {
            if (rx_header.DLC == 2U)
            {
                s_last_heartbeat_tick = now;
                ++s_heartbeat_rx_count;
                if (s_link_state != CAN_LINK_BUS_OFF)
                {
                    s_link_state = CAN_LINK_CONNECTED;
                }
            }
            break;
        }

        default:
            /* Non-protocol CAN ID: ignored */
            break;
    }
}

/* Count FIFO-full events in ISR only; reporting is deferred to the main loop. */
void HAL_CAN_RxFifo0FullCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        ++s_rx_overrun_count;
        s_fault_flags |= CAN_FAULT_FLAG_RX_OVERRUN;
    }
}

/**
  * @brief  CAN error callback (bus error, arbitration lost, bus-off)
  */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        ++s_error_callback_count;
        uint32_t err = HAL_CAN_GetError(hcan);
        CAN_RecordFirstBusFault(CAN_BUS_FAULT_HAL_CALLBACK, err, 0U);
        if ((err & HAL_CAN_ERROR_BOF) != 0U)
        {
            s_link_state = CAN_LINK_BUS_OFF;
            s_drive_cmd.is_fresh = false;
        }
    }
}

#if defined(SPEED_CTRL_HW_COMMISSIONING) || defined(SPEED_CTRL_ENGINEERING)
uint32_t CAN_Protocol_GetAcceptedStopCount(void) { return s_drvf.acc_stop; }
#endif

void CAN_Protocol_GetDriveForensics(CAN_DriveForensics_t *out)
{
    if (out == NULL) return;
    uint32_t primask = __get_PRIMASK(); __disable_irq();
    *out = *(const CAN_DriveForensics_t *)&s_drvf; out->rx_seq = s_rx_sequence; out->rx_seq_init = s_rx_sequence_initialized ? 1U : 0U;
    __set_PRIMASK(primask);
}

bool CAN_Protocol_GetTimeoutSnapshot(CAN_TimeoutSnapshot_t *out)
{
    if (out == NULL || !s_tosnap.frozen) return false;
    *out = *(const CAN_TimeoutSnapshot_t *)&s_tosnap;
    return true;
}

bool CAN_Protocol_IsPeerEverConnected(void)
{
    return s_first_rx_seen != 0U;
}

CAN_Status_t CAN_Protocol_ReinitAndStart(void)
{
    /* Strictly forbidden while armed or driving. */
    if (Vehicle_GetState() != VEHICLE_STATE_DISARMED || Motor_GetCurrentDuty() != 0U)
    {
        return CAN_STATUS_ERROR;
    }
    (void)HAL_CAN_Stop(&hcan1);
    (void)HAL_CAN_DeInit(&hcan1);
    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
        return CAN_STATUS_ERROR;
    }
    if (CAN_ConfigureFilter() != CAN_STATUS_OK)
    {
        return CAN_STATUS_ERROR;
    }
    if (CAN_Protocol_Start() != CAN_STATUS_OK)
    {
        return CAN_STATUS_ERROR;
    }
    return CAN_STATUS_OK;
}
