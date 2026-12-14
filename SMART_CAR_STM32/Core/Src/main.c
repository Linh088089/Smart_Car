/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "encoder.h"
#include "servo.h"
#include "can_protocol.h"
#include "safety.h"
#include "reset_cause.h"
#include "vehicle.h"
#include "encoder_diag_format.h"
#ifdef SPEED_CTRL_ENGINEERING
#include "speed_controller.h"
#endif
#ifdef SPEED_CTRL_HW_COMMISSIONING
#include "speed_controller.h"
#include <math.h>
#endif
#include "safety.h"
#include "reset_cause.h"   /* Safety_GetSequenceState */
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Provisional minimum dwell, NOT proof that the shaft has stopped.
 * A future encoder speed check must also confirm standstill before reversal. */
#define MOTOR_DIRECTION_DWELL_MS 100U


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

CAN_HandleTypeDef hcan1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint32_t motor_direction_stop_tick;
static uint8_t motor_direction_pending;
static volatile uint32_t s_tim6_tick_count = 0U;
static uint32_t s_last_processed_tim6_ticks = 0U;
/* Independent hardware watchdog (LSI ~32 kHz, /32 => ~1 kHz, reload 500 => ~500 ms). Started only after all init
 * succeeded; refreshed once per completed foreground loop. If the loop stalls, the MCU resets and every motor/servo
 * output returns to its reset state (inputs LOW => coast). It supervises firmware liveness only - it is NOT an
 * operator-presence mechanism. */
static IWDG_HandleTypeDef s_hiwdg;
static Vehicle_State_t s_diag_previous_vehicle_state = VEHICLE_STATE_INIT;
static const char* s_diag_previous_vehicle_reason = "BOOT";
static uint8_t s_vehicle_diag_pending = 0U;
static char s_vehicle_diag_report[320];
static uint32_t s_boot_reset_csr;
static EncoderDiagOrigin_t s_encoder_diag_origin = {0};
typedef struct {
  uint32_t event_number, tick_ms, heartbeat_rx_count, heartbeat_age_ms;
  uint32_t rx_count, rx_age_ms, rx_error_count, rx_overrun_count, drive_age_ms;
  uint8_t rising_bits, protocol_faults, safety_faults, wire_faults;
  uint8_t buserr_latched, link_state, vehicle_state, armed;
} FaultEdgeSnapshot_t;
static FaultEdgeSnapshot_t s_first_fault_snapshot;
static FaultEdgeSnapshot_t s_fault_edge_queue[8];
static uint8_t s_fault_edge_head, s_fault_edge_count, s_previous_wire_fault;
static uint32_t s_fault_edge_total, s_fault_edge_dropped;
static uint8_t s_first_fault_seen;
static char s_fault_edge_report[384];
static uint32_t s_fatal_init_stage;
static uint32_t s_fatal_init_detail;
static uint32_t s_can_hal_init_status = UINT32_MAX;
static uint32_t s_can_hal_init_error;
static char s_startup_report[192];

#define STARTUP_FATAL_CAN_INIT  1U
#define STARTUP_FATAL_CAN_START 2U
#define CAN_BOOT_RESET_MAGIC    0x53430000UL
#define CAN_BOOT_RESET_MASK     0xFFFF0000UL
#define CAN_BOOT_RESET_MAX      2U
#define CAN_REINIT_MAX_ATTEMPTS 3U
#define CAN_REINIT_INTERVAL_MS  2000U

static uint8_t s_can_startup_reinit_attempts = 0U;
static uint32_t s_can_startup_last_try_ms = 0U;
static uint8_t s_can_boot_reset_exhausted_logged = 0U;
static uint8_t s_can_boot_bkp_cleared = 0U;
static void Startup_Log(const char *tag, uint32_t value_a, uint32_t value_b);

static uint32_t CAN_BootReset_ReadCount(void)
{
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();
  uint32_t reg = RTC->BKP0R;
  if ((reg & CAN_BOOT_RESET_MASK) != CAN_BOOT_RESET_MAGIC) return 0U;
  return reg & 0xFFU;
}

static void CAN_BootReset_WriteCount(uint32_t count)
{
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();
  RTC->BKP0R = CAN_BOOT_RESET_MAGIC | (count & 0xFFU);
}

static void CAN_StartupRecovery_Process(uint32_t current_tick_ms)
{
  if (CAN_Protocol_IsPeerEverConnected())
  {
    if (!s_can_boot_bkp_cleared)
    {
      CAN_BootReset_WriteCount(0U);
      s_can_boot_bkp_cleared = 1U;
    }
    return;
  }
  /* Only recover while safely DISARMED with motor duty strictly 0. */
  if (Vehicle_GetState() != VEHICLE_STATE_DISARMED || Motor_GetCurrentDuty() != 0U)
  {
    return;
  }
  if ((uint32_t)(current_tick_ms - s_can_startup_last_try_ms) < CAN_REINIT_INTERVAL_MS)
  {
    return;
  }
  s_can_startup_last_try_ms = current_tick_ms;

  if (s_can_startup_reinit_attempts < CAN_REINIT_MAX_ATTEMPTS)
  {
    ++s_can_startup_reinit_attempts;
    CAN_Status_t st = CAN_Protocol_ReinitAndStart();
    Startup_Log("CAN-RECOVER", s_can_startup_reinit_attempts, (uint32_t)st);
    return;
  }

  /* All bounded bxCAN re-init attempts exhausted with zero RX: bounded software reset fallback. */
  uint32_t reset_cnt = CAN_BootReset_ReadCount();
  if (reset_cnt < CAN_BOOT_RESET_MAX)
  {
    CAN_BootReset_WriteCount(reset_cnt + 1U);
    Motor_ForceCoast();
    Startup_Log("CAN-BOOT-RESET", reset_cnt + 1U, CAN_BOOT_RESET_MAX);
    HAL_Delay(20U);
    NVIC_SystemReset();
  }
  else if (!s_can_boot_reset_exhausted_logged)
  {
    s_can_boot_reset_exhausted_logged = 1U;
    Startup_Log("CAN-BOOT-RESET-EXHAUSTED", reset_cnt, CAN_BOOT_RESET_MAX);
  }
}

static void Startup_Log(const char *tag, uint32_t value_a, uint32_t value_b)
{
  if (huart2.Instance == NULL || huart2.gState != HAL_UART_STATE_READY) return;
  int n = snprintf(s_startup_report, sizeof(s_startup_report),
      "[%s t=%lu] a=%lu b=%08lx\r\n", tag,
      (unsigned long)HAL_GetTick(), (unsigned long)value_a, (unsigned long)value_b);
  if (n > 0 && (size_t)n < sizeof(s_startup_report))
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)s_startup_report, (uint16_t)n, 30U);
}


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

static char s_drvf_report[1024];
static char s_tosnap_report[512];
/* Non-blocking, bounded: one IT transfer per report. Retries every loop until the UART is free
 * (last_ms advances only after a successful hand-off) so it cannot be starved by CAN_Diagnostics_Process. */
static void ForensicsDiag_Process(uint32_t current_tick_ms)
{
  static uint32_t last_ms = 0U;
  static uint32_t last_rej_reported = 0U;
  if ((uint32_t)(current_tick_ms - last_ms) < 1000U) return;
  if (huart2.gState != HAL_UART_STATE_READY) return;
  CAN_DriveForensics_t f; CAN_Protocol_GetDriveForensics(&f);
  int n = snprintf(s_drvf_report, sizeof(s_drvf_report),
      "[DRVF t=%lu] rx=%lu dlc6=%lu dlc8=%lu acc_mv=%lu acc_st=%lu "
      "rej_dlc=%lu rej_pl=%lu rej_ext=%lu rej_dup=%lu rej_st=%lu rej_tot=%lu "
      "last_rx=%lu/seq%u acc=%lu/seq%u stop=%lu rx_seq=%u/%u race_prev=%lu\r\n",
      (unsigned long)current_tick_ms, (unsigned long)f.rx_total,
      (unsigned long)f.dlc6, (unsigned long)f.dlc8,
      (unsigned long)f.acc_move, (unsigned long)f.acc_stop,
      (unsigned long)f.rej_dlc, (unsigned long)f.rej_payload,
      (unsigned long)f.rej_mode_ext, (unsigned long)f.rej_seq_dup,
      (unsigned long)f.rej_seq_stale, (unsigned long)f.rej_total,
      (unsigned long)f.last_rx_tick, f.last_rx_seq,
      (unsigned long)f.last_acc_tick, f.last_acc_seq,
      (unsigned long)f.last_stop_tick, f.rx_seq, f.rx_seq_init,
      (unsigned long)f.legacy_race_prevented);
  if (n <= 0 || (size_t)n >= sizeof(s_drvf_report)) { last_ms = current_tick_ms; return; }
  size_t len = (size_t)n;
  if (f.legacy_race_prevented != 0U)
  {
    int r = snprintf(s_drvf_report + len, sizeof(s_drvf_report) - len,
        "[RACE] prevented=%lu loop=%lu wd=%lu lcmd=%lu legacy_age=%lu corrected_age=%lu\r\n",
        (unsigned long)f.legacy_race_prevented, (unsigned long)f.race_loop_tick, (unsigned long)f.race_wd_tick,
        (unsigned long)f.race_last_cmd_tick, (unsigned long)f.race_legacy_age, (unsigned long)f.race_corrected_age);
    if (r > 0 && (size_t)r < sizeof(s_drvf_report) - len) len += (size_t)r;
  }
  if (f.rej_total != last_rej_reported && f.ring_count > 0U)
  {
    for (uint8_t i = 0U; i < f.ring_count && i < CAN_DRV_REJ_RING; i++)
    {
      const uint8_t idx = (uint8_t)((f.ring_head + CAN_DRV_REJ_RING - f.ring_count + i) % CAN_DRV_REJ_RING);
      const CAN_DrvRejEvent_t *e = &f.ring[idx];
      int m = snprintf(s_drvf_report + len, sizeof(s_drvf_report) - len,
          "[DRVF-REJ@%lu] seq=%u rxseq=%u delta=%u dir=%u dlc=%u mode=%u rsn=%u init=%u since_acc=%lu\r\n",
          (unsigned long)e->tick_ms, e->seq, e->rx_seq, e->delta, e->dir, e->dlc, e->mode, e->reason, e->init,
          (unsigned long)e->since_acc_ms);
      if (m <= 0 || (size_t)m >= sizeof(s_drvf_report) - len) break;
      len += (size_t)m;
    }
  }
  if (HAL_UART_Transmit_IT(&huart2, (uint8_t*)s_drvf_report, (uint16_t)len) == HAL_OK)
  {
    last_ms = current_tick_ms;
    last_rej_reported = f.rej_total;
  }
}

static uint8_t s_tosnap_printed = 0U;
static void TimeoutSnapshot_Process(uint32_t current_tick_ms)
{
  (void)current_tick_ms;
  if (s_tosnap_printed || huart2.gState != HAL_UART_STATE_READY) return;
  CAN_TimeoutSnapshot_t snap; bool ok = CAN_Protocol_GetTimeoutSnapshot(&snap);
  if (!ok) return;
  int n = snprintf(s_tosnap_report, sizeof(s_tosnap_report),
      "[TOSNAP src=%u] loop=%lu fresh=%lu lcmd=%lu raw_age=%lu signed_age=%ld neg=%u "
      "drv_rx=%lu last_rx=%lu hb=%lu p_fault=%02x s_fault=%02x link=%u veh=%u arm=%u "
      "rx_seq=%u/%u saf_seq=%u/%u fresh=%u ovf=%lu rxerr=%lu rej=%lu rx=%lu acc=%lu later=%lu\r\n",
      snap.source, (unsigned long)snap.loop_tick_ms, (unsigned long)snap.fresh_tick_ms,
      (unsigned long)snap.last_cmd_tick_ms, (unsigned long)snap.raw_age_ms,
      (long)snap.signed_age_ms, snap.signed_age_negative,
      (unsigned long)snap.drive_rx_tick_ms, (unsigned long)snap.last_rx_tick_ms,
      (unsigned long)snap.heartbeat_tick_ms, snap.protocol_faults, snap.safety_faults,
      snap.link_state, snap.vehicle_state, snap.armed,
      snap.rx_seq, snap.rx_seq_init, snap.safety_seq, snap.safety_seq_init,
      snap.is_fresh, (unsigned long)snap.rx_overrun, (unsigned long)snap.rx_error,
      (unsigned long)snap.rej_total, (unsigned long)snap.rx_total, (unsigned long)snap.acc_total,
      (unsigned long)snap.later_timeouts);
  if (n > 0 && (size_t)n < sizeof(s_tosnap_report) &&
      HAL_UART_Transmit_IT(&huart2, (uint8_t*)s_tosnap_report, (uint16_t)n) == HAL_OK)
    s_tosnap_printed = 1U;   /* only after a successful hand-off, so it is retried until exported */
}

static void CAN_Diagnostics_Process(uint32_t current_tick_ms);
static void Fault_Transition_Diagnostics_Process(uint32_t current_tick_ms);
static void Vehicle_Transition_Diagnostics_Process(uint32_t current_tick_ms);
static void Encoder_Diagnostics_Process(uint32_t current_tick_ms);
static void Encoder_Diagnostics_HandleSerialInput(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void CAN_Diagnostics_Process(uint32_t current_tick_ms)
{
  static uint32_t last_report_ms = 0U;
  static char report[1024];
  if ((uint32_t)(current_tick_ms - last_report_ms) < 1000U) return;
  last_report_ms = current_tick_ms;
  if (huart2.gState != HAL_UART_STATE_READY) return;

  CAN_ProtocolDiagnostics_t d;
  CAN_Protocol_GetDiagnostics(current_tick_ms, &d);
  static uint32_t previous_error_callback_count = 0U;
  const uint32_t callback_delta = d.error_callback_count - previous_error_callback_count;
  previous_error_callback_count = d.error_callback_count;
  int length = snprintf(report, sizeof(report),
      "[CAN t=%lu] hb_rx=%lu age=%lu rx=%lu rx_age=%lu rxerr/ovf=%lu/%lu link=%u busoff=%lu cb=%lu delta=%lu ESR=%08lx TEC=%lu REC=%lu LEC=%lu HAL=%08lx buserr_latch=%u p_fault=%02x s_fault=%02x wire_fault=%02x veh=%u arm=%u drive_age=%lu disarm_rx=%lu first=%u/%u@%lu hal=%08lx esr=%08lx tec=%lu rec=%lu lec=%lu id=%03lx bus_evt=%lu last=%lu/%u/%08lx/%08lx/%03lx fault_edges=%lu dropped=%lu first_fault=%lu/%02x/%02x/%02x\r\n",
      (unsigned long)current_tick_ms, (unsigned long)d.heartbeat_rx_count,
      (unsigned long)d.heartbeat_age_ms, (unsigned long)d.rx_activity_count,
      (unsigned long)d.rx_activity_age_ms, (unsigned long)d.rx_error_count,
      (unsigned long)d.rx_overrun_count, d.link_state, (unsigned long)d.bus_off_count,
      (unsigned long)d.error_callback_count, (unsigned long)callback_delta,
      (unsigned long)d.can_esr, (unsigned long)((d.can_esr >> 24U) & 0xFFU),
      (unsigned long)((d.can_esr >> 16U) & 0xFFU),
      (unsigned long)((d.can_esr >> 4U) & 0x07U), (unsigned long)d.hal_error_code,
      d.bus_error_latched, d.protocol_fault_flags, d.safety_fault_flags, d.published_fault_flags,
      (unsigned)Vehicle_GetState(), Vehicle_IsArmed() ? 1U : 0U,
      (unsigned long)d.drive_command_age_ms,
      (unsigned long)d.disarm_command_rx_count, d.first_bus_fault_seen,
      d.first_bus_fault_reason, (unsigned long)d.first_bus_fault_tick_ms,
      (unsigned long)d.first_bus_fault_hal_error,
      (unsigned long)d.first_bus_fault_esr,
      (unsigned long)((d.first_bus_fault_esr >> 24U) & 0xFFU),
      (unsigned long)((d.first_bus_fault_esr >> 16U) & 0xFFU),
      (unsigned long)((d.first_bus_fault_esr >> 4U) & 0x07U),
      (unsigned long)d.first_bus_fault_tx_id,
      (unsigned long)d.bus_fault_event_count, (unsigned long)d.last_bus_fault_tick_ms,
      d.last_bus_fault_reason, (unsigned long)d.last_bus_fault_hal_error,
      (unsigned long)d.last_bus_fault_esr, (unsigned long)d.last_bus_fault_tx_id,
      (unsigned long)s_fault_edge_total, (unsigned long)s_fault_edge_dropped,
      (unsigned long)s_first_fault_snapshot.tick_ms,
      s_first_fault_snapshot.rising_bits, s_first_fault_snapshot.protocol_faults,
      s_first_fault_snapshot.safety_faults);
  if (length > 0 && (size_t)length < sizeof(report))
  {
    int extra = snprintf(report + length, sizeof(report) - (size_t)length,
        "[CAN-TX t=%lu] telemetry_attempt/success/fail=%lu/%lu/%lu first_rx=%s:%03lx@%lu first_tel_tx=%s:%03lx@%lu notify/start=%lu/%lu\r\n",
        (unsigned long)current_tick_ms,
        (unsigned long)d.telemetry_tx_attempt_count, (unsigned long)d.telemetry_tx_success_count,
        (unsigned long)d.telemetry_tx_failure_count,
        d.rx_activity_count != 0U ? "seen" : "none", (unsigned long)d.first_rx_std_id,
        (unsigned long)d.first_rx_tick_ms,
        d.telemetry_tx_success_count != 0U ? "seen" : "none",
        (unsigned long)d.first_telemetry_tx_std_id, (unsigned long)d.first_telemetry_tx_tick_ms,
        (unsigned long)d.can_notification_status, (unsigned long)d.can_start_status);
    if (extra > 0 && (size_t)extra < sizeof(report) - (size_t)length)
      length += extra;
    if ((size_t)length < sizeof(report))
      (void)HAL_UART_Transmit_IT(&huart2, (uint8_t *)report, (uint16_t)length);
  }
}

/* Capture each rising telemetry fault edge in the foreground, then emit it
 * with interrupt-driven UART. This keeps formatting and UART work out of CAN ISRs. */
static void Fault_Transition_Diagnostics_Process(uint32_t current_tick_ms)
{
  CAN_ProtocolDiagnostics_t d;
  CAN_Protocol_GetDiagnostics(current_tick_ms, &d);
  const uint8_t wire_faults = d.published_fault_flags;
  const uint8_t rising = wire_faults & (uint8_t)~s_previous_wire_fault;
  s_previous_wire_fault = wire_faults;

  if (rising != 0U)
  {
    FaultEdgeSnapshot_t snapshot = {
      .tick_ms = current_tick_ms,
      .heartbeat_rx_count = d.heartbeat_rx_count,
      .heartbeat_age_ms = d.heartbeat_age_ms,
      .rx_count = d.rx_activity_count,
      .rx_age_ms = d.rx_activity_age_ms,
      .rx_error_count = d.rx_error_count,
      .rx_overrun_count = d.rx_overrun_count,
      .drive_age_ms = d.drive_command_age_ms,
      .rising_bits = rising,
      .protocol_faults = d.protocol_fault_flags,
      .safety_faults = d.safety_fault_flags,
      .wire_faults = wire_faults,
      .buserr_latched = d.bus_error_latched,
      .link_state = d.link_state,
      .vehicle_state = (uint8_t)Vehicle_GetState(),
      .armed = Vehicle_IsArmed() ? 1U : 0U
    };
    ++s_fault_edge_total;
    snapshot.event_number = s_fault_edge_total;
    if (!s_first_fault_seen)
    {
      s_first_fault_snapshot = snapshot;
      s_first_fault_seen = 1U;
    }
    if (s_fault_edge_count < (uint8_t)(sizeof(s_fault_edge_queue) / sizeof(s_fault_edge_queue[0])))
    {
      const uint8_t tail = (uint8_t)((s_fault_edge_head + s_fault_edge_count) %
                                      (sizeof(s_fault_edge_queue) / sizeof(s_fault_edge_queue[0])));
      s_fault_edge_queue[tail] = snapshot;
      ++s_fault_edge_count;
    }
    else
    {
      ++s_fault_edge_dropped;
    }
  }

  if (s_fault_edge_count == 0U || huart2.gState != HAL_UART_STATE_READY) return;
  const FaultEdgeSnapshot_t* edge = &s_fault_edge_queue[s_fault_edge_head];
  const FaultEdgeSnapshot_t* first = &s_first_fault_snapshot;
  int n = snprintf(s_fault_edge_report, sizeof(s_fault_edge_report),
      "[FAULT-EDGE #%lu t=%lu] rise=%02x p/s/wire=%02x/%02x/%02x buslat=%u link=%u veh=%u arm=%u "
      "hb=%lu age=%lu rx=%lu age=%lu rxerr/ovf=%lu/%lu drive_age=%lu first_t=%lu first_rise=%02x dropped=%lu\r\n",
      (unsigned long)edge->event_number, (unsigned long)edge->tick_ms,
      edge->rising_bits, edge->protocol_faults, edge->safety_faults, edge->wire_faults,
      edge->buserr_latched, edge->link_state, edge->vehicle_state, edge->armed,
      (unsigned long)edge->heartbeat_rx_count, (unsigned long)edge->heartbeat_age_ms,
      (unsigned long)edge->rx_count, (unsigned long)edge->rx_age_ms,
      (unsigned long)edge->rx_error_count, (unsigned long)edge->rx_overrun_count,
      (unsigned long)edge->drive_age_ms, (unsigned long)first->tick_ms,
      first->rising_bits, (unsigned long)s_fault_edge_dropped);
  if (n > 0 && (size_t)n < sizeof(s_fault_edge_report) &&
      HAL_UART_Transmit_IT(&huart2, (uint8_t*)s_fault_edge_report, (uint16_t)n) == HAL_OK)
  {
    s_fault_edge_head = (uint8_t)((s_fault_edge_head + 1U) %
                                  (sizeof(s_fault_edge_queue) / sizeof(s_fault_edge_queue[0])));
    --s_fault_edge_count;
  }
}

/* One short, nonblocking report per observed vehicle-state transition. */
static void Vehicle_Transition_Diagnostics_Process(uint32_t current_tick_ms)
{
  Vehicle_State_t state = Vehicle_GetState();
  const char* reason = Vehicle_GetLastTransitionReason();
  if (state != s_diag_previous_vehicle_state ||
      strcmp(reason, s_diag_previous_vehicle_reason) != 0)
  {
    CAN_ProtocolDiagnostics_t d;
    CAN_Protocol_GetDiagnostics(current_tick_ms, &d);
    int n = snprintf(s_vehicle_diag_report, sizeof(s_vehicle_diag_report),
        "[VEHICLE t=%lu] %s->%s reason=%s fault=0x%02x hb_age=%lu drive_age=%lu motor=%u/%u/%u ccr=%lu\r\n",
        (unsigned long)current_tick_ms,
        Vehicle_GetStateString(s_diag_previous_vehicle_state), Vehicle_GetStateString(state),
        reason, Safety_GetFaultFlags(),
        (unsigned long)d.heartbeat_age_ms, (unsigned long)d.drive_command_age_ms,
        (unsigned)Motor_GetState(), (unsigned)Motor_GetCurrentDuty(),
        (unsigned)Motor_GetCurrentDirection(), (unsigned long)TIM1->CCR1);
    s_vehicle_diag_pending = (uint8_t)(n > 0 && (size_t)n < sizeof(s_vehicle_diag_report));
    s_diag_previous_vehicle_state = state;
    s_diag_previous_vehicle_reason = reason;
  }
  if (s_vehicle_diag_pending && huart2.gState == HAL_UART_STATE_READY &&
      HAL_UART_Transmit_IT(&huart2, (uint8_t *)s_vehicle_diag_report,
                          (uint16_t)strlen(s_vehicle_diag_report)) == HAL_OK)
    s_vehicle_diag_pending = 0U;

  /* Non-blocking 32-bit-only UART emission for [DIST-SESSION], [DIST-FAULT], and [ARM-EVT] (no newlib-nano %lld/%f). */
  if (!s_vehicle_diag_pending && huart2.gState == HAL_UART_STATE_READY)
  {
    Vehicle_DistFaultLog_t df;
    Vehicle_DistSpeedLog_t dsp;
    Vehicle_DistSessionLog_t ds;
    Vehicle_ArmEvent_t ae;
    int n = 0;
    if (Vehicle_TakeDistFaultLog(&df)) {
      n = snprintf(s_vehicle_diag_report, sizeof(s_vehicle_diag_report),
          "[DIST-FAULT t=%lu] reason=%u duty=%u ticks=%ld target=%lu\r\n",
          (unsigned long)current_tick_ms, (unsigned)df.reason, (unsigned)df.duty_pct,
          (long)df.ticks, (unsigned long)df.target_ticks);
    } else if (Vehicle_TakeDistSpeedLog(&dsp)) {
      n = snprintf(s_vehicle_diag_report, sizeof(s_vehicle_diag_report),
          "[DIST-SPD-UPD t=%lu] seq=%u req=%u mode=%u->%u target=%u->%u ok=%u rej=%u duty=%u ccr=%lu spd=%ldmm/s\r\n",
          (unsigned long)current_tick_ms, (unsigned)dsp.seq, (unsigned)dsp.req_id,
          (unsigned)dsp.old_mode, (unsigned)dsp.new_mode,
          (unsigned)dsp.old_target, (unsigned)dsp.new_target,
          (unsigned)dsp.ok, (unsigned)dsp.rej,
          (unsigned)dsp.applied_duty, (unsigned long)TIM1->CCR1, (long)dsp.speed_mms);
    } else if (Vehicle_TakeDistSessionLog(&ds)) {
      n = snprintf(s_vehicle_diag_report, sizeof(s_vehicle_diag_report),
          "[DIST-SESSION t=%lu] start=%ld stop=%ld final=%ld delta=%ld coast=%ld "
          "stop_mm=%ld final_mm=%ld coast_mm=%ld target_mm=%lu err_mm=%ld "
          "v_cut=%ld rem_cut=%ld pwm=%u/%u mpt_nm=%lu reason=%s\r\n",
          (unsigned long)current_tick_ms, (long)ds.start_ticks, (long)ds.stop_ticks,
          (long)ds.final_ticks, (long)ds.delta_ticks, (long)ds.coasting_ticks,
          (long)ds.stop_mm, (long)ds.final_mm, (long)ds.coasting_mm,
          (unsigned long)ds.target_mm, (long)ds.stopping_err_mm,
          (long)ds.cutoff_vel_mms, (long)ds.rem_at_cutoff_mm,
          (unsigned)ds.cfg_pwm_pct, (unsigned)ds.peak_pwm_pct,
          (unsigned long)ds.mpt_nm, ds.reason ? ds.reason : "STOP");
    } else if (Vehicle_TakeArmEventLog(&ae)) {
      n = snprintf(s_vehicle_diag_report, sizeof(s_vehicle_diag_report),
          "[ARM-EVT #%lu t=%lu] %s %u->%u arm=%u->%u fault=0x%02x dr=%u seq=%u duty=%u dist=%ld reason=%s\r\n",
          (unsigned long)ae.seq, (unsigned long)ae.timestamp_ms,
          ae.is_first_cause ? "FIRST_CAUSE" : "FOLLOW_UP",
          (unsigned)ae.prev_state, (unsigned)ae.new_state,
          (unsigned)ae.prev_armed, (unsigned)ae.new_armed,
          (unsigned)ae.fault_flags, (unsigned)ae.dist_reason,
          (unsigned)ae.dist_seq, (unsigned)ae.duty_pct,
          (long)ae.dist_mm, ae.reason ? ae.reason : "NONE");
    }
    if (n > 0 && (size_t)n < sizeof(s_vehicle_diag_report)) {
      (void)HAL_UART_Transmit_IT(&huart2, (uint8_t *)s_vehicle_diag_report, (uint16_t)n);
    }
  }
}

#ifdef SPEED_CTRL_HW_COMMISSIONING
#ifndef SPEED_CTRL_APP_COMMISSIONING
static char s_pi_line[16];
static uint8_t s_pi_len;
static bool s_pi_discard;
#endif
static const char *s_pi_reply;
#ifndef SPEED_CTRL_APP_COMMISSIONING

/* The local UART can grant one trial or cancel it. It cannot ARM, clear faults,
 * or supply the fresh operator-controlled manual DRIVE lease. */
static bool PiBench_ConsumeSerial(uint8_t ch)
{
  if (s_pi_discard) {
    if (ch == '\r' || ch == '\n') s_pi_discard = false;
    return true;
  }
  if (s_pi_len == 0U && ch != '!') return false;
  if (ch != '\r' && ch != '\n') {
    if (ch >= 0x20U && ch <= 0x7eU && s_pi_len < sizeof(s_pi_line) - 1U) s_pi_line[s_pi_len++] = (char)ch;
    else { s_pi_len = 0U; s_pi_discard = true; }
    return true;
  }
  s_pi_line[s_pi_len] = '\0';
  s_pi_len = 0U;
  if (strcmp(s_pi_line, "!PI STOP") == 0) {
    Vehicle_PiBenchCancel();
    s_pi_reply = "LOCAL_STOP_REQUEST";
  } else {
    const uint8_t target = strcmp(s_pi_line, "!PI BENCH 30") == 0 ? 30U :
                           strcmp(s_pi_line, "!PI BENCH 50") == 0 ? 50U :
                           strcmp(s_pi_line, "!PI BENCH 75") == 0 ? 75U : 0U;
    s_pi_reply = target == 0U ? "INVALID_REQUEST" :
        Vehicle_PiBenchGrant(target, HAL_GetTick()) ? "GRANTED_WAIT_HOLD" : "REJECTED_INTERLOCK";
  }
  return true;
}

#endif
static void PiBench_Telemetry(uint32_t now)
{
  static char report[224];
  static uint32_t last;
  static uint8_t last_phase;
  if (huart2.gState != HAL_UART_STATE_READY) return;
  uint8_t target;
  uint32_t start;
  const char *reason;
  const uint8_t phase = Vehicle_PiBenchStatus(&target, &start, &reason);
  if (!s_pi_reply && phase == last_phase && (phase != 2U || now - last < 100U)) return;
  const SpeedController_Output_t out = SpeedController_GetOutput();
  const float speed = Encoder_GetWheelSpeed();
  const long meas = isfinite(speed) && fabsf(speed) < 100.0f ? (long)(speed * 1000.0f) : -999999L;
  const long err = meas == -999999L ? meas : (long)target * 10L - meas;
  int n = snprintf(report, sizeof report, "[PIBENCH t=%lu] phase=%u start=%lu target=%umms sp=%ldmms meas=%ldmms err=%ldmms duty=%u pi_req=%u CAN=0x%02x reason=%s reply=%s\r\n",
      (unsigned long)now, (unsigned)phase, (unsigned long)start, (unsigned)target * 10U,
      (long)(out.setpoint_mps * 1000.0f), meas, err, (unsigned)Motor_GetCurrentDuty(), (unsigned)out.duty_pct,
      (unsigned)CAN_Protocol_GetPublishedFaultFlags(), reason, s_pi_reply ? s_pi_reply : "-");
  if (n > 0 && (size_t)n < sizeof report && HAL_UART_Transmit_IT(&huart2, (uint8_t *)report, (uint16_t)n) == HAL_OK) {
    last = now; last_phase = phase; s_pi_reply = NULL;
  }
}
#endif

#ifdef SPEED_CTRL_ENGINEERING
/* Observation only: keep this off the command path and never wait for UART. */
static void EngineeringVelocity_Diagnostics(uint32_t now)
{
  static uint32_t last;
  static SpeedController_State_t prior;
  static char report[160];
  const SpeedController_Output_t out = SpeedController_GetOutput();
  if ((out.state == prior && (out.state != SPEED_STATE_RUNNING || now - last < 100U)) ||
      huart2.gState != HAL_UART_STATE_READY) return;
  int n = snprintf(report, sizeof report,
      "[PIENG t=%lu] state=%u reason=%u target=%ldmms sp=%ldmms meas=%ldmms pi_req=%u duty=%u arm=%u\r\n",
      (unsigned long)now, (unsigned)out.state, (unsigned)out.reason,
      (long)(1000.0f*out.target_mps), (long)(1000.0f*out.setpoint_mps), (long)(1000.0f*out.measured_mps),
      (unsigned)out.duty_pct, (unsigned)Motor_GetCurrentDuty(), Vehicle_IsArmed() ? 1U : 0U);
  if (n > 0 && (size_t)n < sizeof report && HAL_UART_Transmit_IT(&huart2, (uint8_t*)report, (uint16_t)n) == HAL_OK) {
    last = now; prior = out.state;
  }
}
#endif

/* Read-only encoder/servo monitor. UART 'z' snapshots a diagnostic origin;
 * it never resets TIM2 or the encoder accumulator used by CAN odometry. */
static void Encoder_Diagnostics_HandleSerialInput(void)
{
#if defined(SPEED_CTRL_HW_COMMISSIONING) && !defined(SPEED_CTRL_APP_COMMISSIONING)
  if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET)
  {
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    s_pi_len = 0U; s_pi_discard = true;
    Vehicle_PiBenchCancel();
    return;
  }
#endif
  if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)
  {
    uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFFU);
#if defined(SPEED_CTRL_HW_COMMISSIONING) && !defined(SPEED_CTRL_APP_COMMISSIONING)
    if (PiBench_ConsumeSerial(ch)) return;
#endif
    if (ch == (uint8_t)'z' || ch == (uint8_t)'Z')
    {
      EncoderDiag_SetOrigin(&s_encoder_diag_origin, Encoder_GetCount(),
                            (int64_t)(Encoder_GetDistance() * 1000.0f));
    }
  }
}

static void Encoder_Diagnostics_Process(uint32_t current_tick_ms)
{
  static uint32_t last_report_ms = 0U;
  static char report[384];
  if ((uint32_t)(current_tick_ms - last_report_ms) < 500U) return;
  last_report_ms = current_tick_ms;
  if (huart2.gState != HAL_UART_STATE_READY) return;

  int64_t ticks = Encoder_GetCount();
  int64_t relative_ticks = EncoderDiag_RelativeTicks(&s_encoder_diag_origin, ticks);
  int32_t speed_mms = (int32_t)(Encoder_GetWheelSpeed() * 1000.0f);
  int64_t distance_mm = EncoderDiag_RelativeDistanceMm(&s_encoder_diag_origin,
                                  (int64_t)(Encoder_GetDistance() * 1000.0f));
  int32_t rpm_x10 = (int32_t)(Encoder_GetRPM() * 10.0f);
  int32_t servo_angle_ddeg = (int32_t)(Servo_GetAngle() * 10.0f);
  uint16_t servo_min_us, servo_center_us, servo_max_us;
  (void)Servo_GetLimits(&servo_min_us, &servo_center_us, &servo_max_us);
  char ticks_text[24], relative_ticks_text[24], distance_text[24];
  (void)EncoderDiag_FormatInt64(ticks_text, sizeof(ticks_text), ticks);
  (void)EncoderDiag_FormatInt64(relative_ticks_text, sizeof(relative_ticks_text), relative_ticks);
  (void)EncoderDiag_FormatInt64(distance_text, sizeof(distance_text), distance_mm);

  int length = snprintf(report, sizeof(report),
      "[ENC t=%lu] raw=%lu ticks=%s delta=%ld rel=%s speed=%ldmm/s dist=%smm rpm10=%ld servo=%u angle_cmd=%ldddeg pulse=%uus lim=%u/%u/%u max=%ldddeg inv=%u origin_reset=%u (z=zero-ref)\r\n",
      (unsigned long)current_tick_ms, (unsigned long)TIM2->CNT,
      ticks_text, (long)Encoder_GetDeltaCount(), relative_ticks_text,
      (long)speed_mms, distance_text, (long)rpm_x10,
      (unsigned)Servo_GetState(), (long)servo_angle_ddeg,
      (unsigned)Servo_GetPulseWidth(), (unsigned)servo_min_us,
      (unsigned)servo_center_us, (unsigned)servo_max_us,
      (long)(Servo_GetMaxAngle() * 10.0f), Servo_IsInverted() ? 1U : 0U,
      (unsigned)s_encoder_diag_origin.reset_pending);
  if (length > 0 && (size_t)length < sizeof(report) &&
      HAL_UART_Transmit_IT(&huart2, (uint8_t *)report, (uint16_t)length) == HAL_OK)
  {
    EncoderDiag_ClearResetPending(&s_encoder_diag_origin);
  }
}

/** Force DRV8871 IN1/IN2 LOW (coast), including before HAL/TIM1 init.
 * No HAL handle, delay, interrupt or SysTick is needed. PA8 is deliberately
 * taken out of AF mode: disabling TIM1/setting CCR1 alone can leave it floating.
 * Two GPIO ports cannot switch atomically; external hardware must provide
 * a fail-safe motor power inhibit if transient-free shutdown is required.
 */
void Motor_ForceCoast(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
  (void)RCC->AHB1ENR; /* Complete clock enable before GPIO access. */

  /* 1. Access TIM1 only if its bus clock is already enabled. Safe even when
   *    htim1.Instance is NULL, or HAL_TIM_*_Init has returned an error.
   *    Shut down Main Output Enable (MOE) and counter first so TIM1_CH1 output
   *    immediately falls to its configured IDLE state (LOW / 0V).
   *    Latching CCR1=0 via TIM_EGR_UG ensures shadow register is synchronously cleared. */
  if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U)
  {
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE);
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->CCR1 = 0U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR &= ~TIM_SR_UIF;
  }

  /* 2. Force PA8 to GPIO Output LOW (IN1 = 0) */
  GPIOA->BSRR = (uint32_t)GPIO_PIN_8 << 16U;
  GPIOA->OTYPER &= ~(uint32_t)GPIO_PIN_8;
  GPIOA->MODER = (GPIOA->MODER & ~(3UL << 16U)) | (1UL << 16U);

  /* 3. Force PB10 (D6) to GPIO Output LOW (IN2 = 0). PB4 is NJTRST. */
  GPIOB->BSRR = (uint32_t)GPIO_PIN_10 << 16U;
  GPIOB->OTYPER &= ~(uint32_t)GPIO_PIN_10;
  GPIOB->MODER = (GPIOB->MODER & ~(3UL << 20U)) | (1UL << 20U);
  motor_direction_pending = 0U;
  __DSB();
  __set_PRIMASK(primask);
}

/** Foreground-only preparation; leaves both inputs LOW throughout the dwell.
 * It does not start drive. Call only after HAL_Init/SystemClock_Config.
 */
void Motor_BeginDirectionChange(void)
{
  Motor_ForceCoast();
  motor_direction_stop_tick = HAL_GetTick();
  motor_direction_pending = 1U;
}

/** A future controller must supply fresh, measured encoder standstill.
 * No encoder/RPM logic exists yet, so the application must not pass 1 by guess.
 * Readiness does NOT enable PWM, restore PA8 AF, or raise IN2.
 */
uint8_t Motor_DirectionChangeReady(uint8_t stationary_confirmed)
{
  return (uint8_t)((motor_direction_pending != 0U) &&
                   (stationary_confirmed != 0U) &&
                   ((uint32_t)(HAL_GetTick() - motor_direction_stop_tick) >=
                    MOTOR_DIRECTION_DWELL_MS));
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* Establish coast before HAL, clock setup or any fallible peripheral init. */
  Motor_ForceCoast();
  /* Capture RCC reset flags early and clear RMVF so subsequent boots never report stale flags. */
  s_boot_reset_csr = ResetCause_CaptureAndClear(&RCC->CSR, RCC_CSR_RMVF);


  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  /* Bring up the diagnostic UART before CAN so a CAN init/start failure is
   * observable before the fail-safe Error_Handler stops foreground work. */
  MX_USART2_UART_Init();
  Startup_Log("BOOT", s_boot_reset_csr, CAN_BootReset_ReadCount());
  if ((s_boot_reset_csr & RCC_CSR_PORRSTF) != 0U)
  {
    CAN_BootReset_WriteCount(0U);
  }
  MX_CAN1_Init();
  s_fatal_init_stage = 0U;
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  Motor_Init();
  Encoder_Init();
  Encoder_Start();
  Servo_Init();
  CAN_Protocol_Init();
  Safety_Init();
  Vehicle_Init();
  {
    CAN_ProtocolDiagnostics_t startup_diag;
    CAN_Protocol_GetDiagnostics(HAL_GetTick(), &startup_diag);
    Startup_Log("CAN-INITIAL-FAULT", startup_diag.protocol_fault_flags,
                ((uint32_t)startup_diag.safety_fault_flags << 16U) |
                ((uint32_t)startup_diag.published_fault_flags << 8U) |
                (startup_diag.bus_error_latched ? 1U : 0U));
  }
  /* Do not expose CAN RX callbacks to the FSM until every consumer is initialized.
   * Bounded retry on power-up handles transceiver / CAN_RX settling without hanging
   * before IWDG initialization; runtime CAN_StartupRecovery_Process handles any remaining fault. */
  {
    CAN_Status_t can_start_res = CAN_STATUS_ERROR;
    for (uint8_t attempt = 0U; attempt < 5U; ++attempt)
    {
      can_start_res = CAN_Protocol_Start();
      if (can_start_res == CAN_STATUS_OK) break;
      HAL_Delay(120U);
    }
    if (can_start_res != CAN_STATUS_OK)
    {
      CAN_ProtocolDiagnostics_t startup_diag;
      CAN_Protocol_GetDiagnostics(HAL_GetTick(), &startup_diag);
      s_fatal_init_stage = STARTUP_FATAL_CAN_START;
      s_fatal_init_detail = startup_diag.first_bus_fault_hal_error;
      Startup_Log("CAN-START-RETRY-DEFERRED", startup_diag.first_bus_fault_reason,
                  startup_diag.first_bus_fault_hal_error);
    }
  }
  {
    CAN_ProtocolDiagnostics_t startup_diag;
    CAN_Protocol_GetDiagnostics(HAL_GetTick(), &startup_diag);
    Startup_Log("CAN-START-OK", startup_diag.can_notification_status,
                startup_diag.can_start_status);
  }
  HAL_TIM_Base_Start_IT(&htim6);
  {
    static char boot_report[144];
    int n = snprintf(boot_report, sizeof(boot_report),
        "[BOOT] reset_csr=0x%08lx motor=COAST IN1=%u IN2=%u PA8_mode=%lu PB10_mode=%lu TIM1_CCR1=%lu\r\n",
        (unsigned long)s_boot_reset_csr,
        (unsigned)((GPIOA->ODR & GPIO_PIN_8) != 0U),
        (unsigned)((GPIOB->ODR & GPIO_PIN_10) != 0U),
        (unsigned long)((GPIOA->MODER >> 16U) & 3U),
        (unsigned long)((GPIOB->MODER >> 8U) & 3U),
        (unsigned long)TIM1->CCR1);
    if (n > 0 && (size_t)n < sizeof(boot_report))
      (void)HAL_UART_Transmit_IT(&huart2, (uint8_t *)boot_report, (uint16_t)n);
  }

  /* USER CODE END 2 */

  s_hiwdg.Instance = IWDG;
  s_hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  s_hiwdg.Init.Reload = 500U;
  if (HAL_IWDG_Init(&s_hiwdg) != HAL_OK)
  {
    Error_Handler();
  }

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t current_tick_ms = HAL_GetTick();

    /* 1. Update time and feedback */
    uint32_t current_tim6_ticks;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    current_tim6_ticks = s_tim6_tick_count;
    __set_PRIMASK(primask);

    uint32_t elapsed_ticks = current_tim6_ticks - s_last_processed_tim6_ticks;
    if (elapsed_ticks > 0U)
    {
      s_last_processed_tim6_ticks = current_tim6_ticks;

      /* Actual dt calculated from hardware timer ticks (each tick = 10 ms = 0.010s) */
      float actual_dt = (float)elapsed_ticks * 0.010f;
      Encoder_Update(actual_dt);
      Motor_SetStationaryFeedback(Encoder_IsStationary());
      Servo_Process(actual_dt);
    }

    /* 2. Process CAN Protocol */
    CAN_Protocol_Process(current_tick_ms);
    CAN_StartupRecovery_Process(current_tick_ms);

    /* 3. Evaluate Safety */
    Safety_Process(current_tick_ms);
    Fault_Transition_Diagnostics_Process(current_tick_ms);

    /* 4. Coordinate Vehicle State Machine */
    Vehicle_Process(current_tick_ms);
    Vehicle_Transition_Diagnostics_Process(current_tick_ms);

    /* 5. Coordinate Motor & Actuators */
    Motor_Process();

#ifdef SPEED_CTRL_HW_COMMISSIONING
    PiBench_Telemetry(current_tick_ms);
#endif
#ifdef SPEED_CTRL_ENGINEERING
    EngineeringVelocity_Diagnostics(current_tick_ms);
#endif
    /* 6. Non-blocking Telemetry transmission */
    CAN_Protocol_SendTelemetry(current_tick_ms);
    CAN_Diagnostics_Process(current_tick_ms);
    ForensicsDiag_Process(current_tick_ms);
    TimeoutSnapshot_Process(current_tick_ms);
    Encoder_Diagnostics_HandleSerialInput();
    Encoder_Diagnostics_Process(current_tick_ms);

    (void)HAL_IWDG_Refresh(&s_hiwdg);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  s_fatal_init_stage = STARTUP_FATAL_CAN_INIT;
  HAL_StatusTypeDef can_init_status = HAL_ERROR;
  for (uint8_t attempt = 0U; attempt < 5U; ++attempt)
  {
    can_init_status = HAL_CAN_Init(&hcan1);
    if (can_init_status == HAL_OK) break;
    HAL_Delay(120U);
  }
  s_can_hal_init_status = (uint32_t)can_init_status;
  s_can_hal_init_error = HAL_CAN_GetError(&hcan1);
  s_fatal_init_detail = s_can_hal_init_error;
  Startup_Log("CAN-HAL-INIT", s_can_hal_init_status, s_can_hal_init_error);
  /* Do not hang in Error_Handler before IWDG: runtime CAN_StartupRecovery_Process
   * will perform bounded bxCAN re-init and safe DISARMED reset fallback if needed. */
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 83;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : MOTOR_IN2_Pin */
  GPIO_InitStruct.Pin = MOTOR_IN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MOTOR_IN2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    s_tim6_tick_count++;
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* Startup diagnostics are emitted once before IRQs are disabled. This path
   * is only reached on fatal initialization errors; no periodic logging. */
  Startup_Log("FATAL", s_fatal_init_stage, s_fatal_init_detail);
  /* Latch outputs LOW before the permanent error loop; no HAL stop call. */
  __disable_irq();
  Motor_ForceCoast();

  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
