#include "diag/flight_recorder.h"
#include <esp_heap_caps.h>
#include <driver/twai.h>
#include "can_gateway/can_gateway.h"
#include "command/command_parser.h"

static FrCore s_fr;
static uint8_t s_prev_veh = 0xFF;
static uint32_t s_meta[32];   /* meta[30]=ring head, meta[31]=filled (set at dump start) */
static int16_t s_dump = -1;   /* -1 idle, -2 pending, 0..7 meta lines, 8.. ring */
static uint16_t s_dump_i;

void FlightRecorder_Rec(uint8_t id, uint8_t a, uint16_t b, uint32_t c, uint32_t d)
{
    const uint32_t now = millis();
    if (id == FR_TXD) { if ((b >> 8) == 0U) s_fr.last_stop_tx_ms = now; else s_fr.last_drv_tx_ms = now; }
    fr_rec(&s_fr, now, id, a, b, c, d);
}
void FlightRecorder_RecStr(uint8_t id, uint8_t a, const char* s, uint32_t d)
{
    fr_rec(&s_fr, millis(), id, a, 0, (uint32_t)(uintptr_t)s, d);   /* literal address; resolved offline from firmware.elf */
}
/* Records a TWAI submit/alert with queue depth and cumulative tx_failed_count. NOTE: tx_failed_count is global; it is
 * never attributed to a specific CAN identifier. ESP_OK here means ENQUEUED, not transmitted on the wire. */
void FlightRecorder_NoteTx(uint8_t id, uint8_t err, uint8_t dir, uint8_t duty, uint32_t alerts)
{
    twai_status_info_t st = {};
    (void)twai_get_status_info(&st);
    const uint32_t ws_age = millis() - s_fr.ws_rx_ms;
    FlightRecorder_Rec(id, err, (uint16_t)(((uint16_t)dir << 8) | duty), id == FR_TXD ? (ws_age > 0xFFFFU ? 0xFFFFU : ws_age) : alerts,
                       ((uint32_t)st.msgs_to_tx << 24) | (st.tx_failed_count & 0xFFFFFFU));
}
void FlightRecorder_NoteWsRx(uint32_t rx_ms) { s_fr.ws_rx_ms = rx_ms; }
uint32_t FlightRecorder_WsAgeMs(void) { return millis() - s_fr.ws_rx_ms; }
void FlightRecorder_LoopBegin(void) { fr_loop_begin(&s_fr, micros(), millis(), CommandParser_GetState().armed_session); }
void FlightRecorder_LoopEnd(void) { fr_loop_end(&s_fr, micros()); }
void FlightRecorder_Func(uint8_t fn, uint32_t t0_us) { fr_func(&s_fr, fn, micros() - t0_us); }

void FlightRecorder_Trigger(uint8_t kind)
{
    const uint32_t now = millis();
    if (!fr_freeze(&s_fr, now, kind)) return;
    const ControllerState_t& cs = CommandParser_GetState();
    const TelemetryData_t& t = CanGateway_GetTelemetry();
    twai_status_info_t st = {};
    (void)twai_get_status_info(&st);
    uint32_t* m = s_meta;
    m[0] = now; m[1] = kind;
    m[2] = (cs.armed_session ? 1U : 0U) | (cs.arm_pending ? 2U : 0U) | (cs.voice_motion_active ? 4U : 0U) | (cs.stop_required ? 8U : 0U);
    m[3] = cs.active_controller_id;
    m[4] = now - cs.last_command_time_ms;           /* last ACCEPTED drive age */
    m[5] = now - s_fr.last_drv_tx_ms;               /* last DRIVE TWAI-submit age */
    m[6] = now - s_fr.last_stop_tx_ms;              /* last STOP TWAI-submit age */
    m[7] = now - s_fr.ws_rx_ms;                     /* last WS DRIVE/STOP receive age */
    m[8] = s_fr.last_win_gap_ms; m[9] = s_fr.last_win_gap_at_ms;
    m[10] = s_fr.armed_gap_max_ms; m[11] = s_fr.armed_gap_at_ms;
    m[12] = s_fr.gap_evt_count; m[13] = s_fr.gap_bad_count_armed;
    m[14] = st.msgs_to_tx; m[15] = st.tx_failed_count;
    m[16] = (uint32_t)st.state | (st.tx_error_counter << 8) | (st.rx_error_counter << 16);
    m[17] = (t.system.is_fresh ? 1U : 0U) | ((uint32_t)t.system.vehicle_state << 8) | ((uint32_t)t.system.fault_flags << 16);
    m[18] = now - t.system.last_rx_tick_ms;
    m[19] = heap_caps_get_free_size(MALLOC_CAP_8BIT); m[20] = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
    m[21] = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    m[22] = CanGateway_GetFaultEpoch(); m[23] = CanGateway_GetErrorFlags();
    for (uint8_t i = 0; i < FRF_COUNT; ++i) m[24 + i] = s_fr.win_fn_us[i];
    s_dump = -2;   /* pending: dump starts only after the ring has stopped recording */
}

/* Paced and non-blocking: writes only when the UART TX buffer has room, so it cannot stall loopTask.
 * 'S' = 8 meta lines, then 'R' = FR_CAP raw ring slots in memory order (host sorts oldest-first using head in meta[24]). */
static void dump_pump(void)
{
    if (s_dump < 0) return;
    static const char H[] = "0123456789abcdef";
    for (uint8_t n = 0; n < 4 && Serial.availableForWrite() >= 40; ++n) {
        const bool meta = s_dump < 8;
        if (!meta && s_dump_i >= s_fr.filled) { s_dump = -1; return; }
        const uint8_t* q = meta ? (const uint8_t*)&s_meta[s_dump * 4] : (const uint8_t*)&s_fr.ring[s_dump_i++];
        char line[36]; line[0] = meta ? 'S' : 'R';
        for (uint8_t i = 0; i < 16; ++i) { line[1 + 2 * i] = H[q[i] >> 4]; line[2 + 2 * i] = H[q[i] & 15]; }
        line[33] = '\n'; Serial.write((const uint8_t*)line, 34);
        if (meta) ++s_dump;
    }
}

void FlightRecorder_Poll(uint32_t now_ms)
{
    const TelemetryData_t& t = CanGateway_GetTelemetry();
    if (t.system.is_fresh && t.system.vehicle_state_valid && t.system.vehicle_state != s_prev_veh) {
        const uint8_t v = t.system.vehicle_state;
        fr_rec(&s_fr, now_ms, FR_STMV, s_prev_veh, (uint16_t)(v | ((uint16_t)t.system.fault_flags << 8)), now_ms - t.system.last_rx_tick_ms, 0);
        if (v == 6U && s_prev_veh >= 2U && s_prev_veh <= 5U) FlightRecorder_Trigger(1);   /* kind=1: STM32 FAULT from an armed state */
        s_prev_veh = v;
    }
    /* kind=4: first armed loop gap >= FR_GAP_BAD_MS (150 ms) seen by fr_loop_begin.
     * This fires even when ARM is kept — it captures the scheduling stall that
     * starves the DRIVE refresh, before a motor interruption occurs.
     * DIAGNOSTIC ONLY: does not change any safety state. */
    if (s_fr.gap_arm_bad_ms && !s_fr.frozen) {
        FlightRecorder_Trigger(4);
    }
    if (fr_window_roll(&s_fr, now_ms)) fr_window_clear(&s_fr);
    while (Serial.available()) {
        const int ch = Serial.read();
        if (ch == 'F') { fr_unfreeze(&s_fr); s_dump = -1; s_prev_veh = 0xFF; }                        /* explicit diagnostic reset */
        else if (ch == 'D' && s_fr.frozen) { s_meta[30] = s_fr.head; s_meta[31] = s_fr.filled; s_dump = 0; s_dump_i = 0; }            /* re-dump */
    }
    if (s_dump == -2 && s_fr.frozen) {
        if (s_fr.post && (uint32_t)(now_ms - s_fr.trigger_ms) > 1000U) s_fr.post = 0;   /* bounded wait */
        if (s_fr.post == 0U) { s_meta[30] = s_fr.head; s_meta[31] = s_fr.filled; s_dump = 0; s_dump_i = 0; }
    }
    dump_pump();
}

void FlightRecorder_PrintSummary(void)
{
    Serial.printf("[FR] %u %lu %lu %lu %lu\n", s_fr.frozen ? s_fr.trigger_kind : 0U, (unsigned long)s_fr.gap_evt_count,
                  (unsigned long)s_fr.gap_bad_count_armed, (unsigned long)s_fr.armed_gap_max_ms, (unsigned long)s_fr.last_win_gap_ms);
}
