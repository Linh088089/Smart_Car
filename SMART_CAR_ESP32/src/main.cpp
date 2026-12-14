/**
  ******************************************************************************
  * @file    main.cpp
  * @brief   ESP32 Smart Car Gateway - Main Orchestrator (Task 08)
  *          Coordinates CAN Gateway, Wi-Fi SoftAP, WebSocket Server & Command Safety
  ******************************************************************************
  * @attention
  *
  * Strict Safety Policies:
  * 1. Cold boot or reconnect NEVER automatically commands motion or ARM.
  * 2. Live motion requires a user ARM and a new STM32 READY acknowledgement.
  * 3. Disconnect of controller client immediately drops motion setpoint to STOP.
  * 4. E-Stop has universal priority and fires CAN 0x050 immediately.
  *
  ******************************************************************************
  */

#include <Arduino.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "can_gateway/can_gateway.h"
#include "wifi/wifi_manager.h"
#include "command/command_parser.h"
#include "websocket/websocket_server.h"
#include "diag/flight_recorder.h"

static uint32_t s_last_diag_ms = 0;
static uint32_t s_last_disarm_reported = 0;
static bool s_link_diag_initialized = false;
static bool s_prev_can_online = false;
static bool s_prev_stm_online = false;

void setup()
{
    // Keep the once-per-second diagnostics buffered so serial output does not
    // stall the foreground loop that schedules CAN heartbeats. 4096 B absorbs a
    // full DIAG burst (~900 B) at 115200 baud (~78 ms drain) without blocking;
    // the DIAG block below additionally defers when even this buffer is busy.
    (void)Serial.setTxBufferSize(4096);
    Serial.begin(115200);
    delay(200);
    const esp_reset_reason_t reset_reason = esp_reset_reason();
    const char* reset_label = "UNKNOWN";
    switch (reset_reason) {
        case ESP_RST_POWERON: reset_label = "POWERON"; break;
        case ESP_RST_EXT: reset_label = "EXTERNAL"; break;
        case ESP_RST_SW: reset_label = "SOFTWARE"; break;
        case ESP_RST_PANIC: reset_label = "PANIC"; break;
        case ESP_RST_INT_WDT: reset_label = "INT_WDT"; break;
        case ESP_RST_TASK_WDT: reset_label = "TASK_WDT"; break;
        case ESP_RST_WDT: reset_label = "WDT"; break;
        case ESP_RST_DEEPSLEEP: reset_label = "DEEPSLEEP"; break;
        case ESP_RST_BROWNOUT: reset_label = "BROWNOUT"; break;
        case ESP_RST_SDIO: reset_label = "SDIO"; break;
        default: break;
    }
    Serial.printf("[BOOT] reset=%u(%s) uptime_ms=%lu heap=%lu\n", (unsigned)reset_reason, reset_label,
                  (unsigned long)millis(), (unsigned long)ESP.getFreeHeap());

    Serial.println("\n[SMART CAR ESP32] ws://192.168.4.1/ws CAN 500k GPIO16/17");

    /* 1. Initialize DISARMED; no actuation until explicit user ARM. */
    CommandParser_Init(false); // Task 08 live dispatch; explicit ARM is still mandatory.

    /* 2. Initialize and Start TWAI CAN Gateway */
    if (CanGateway_Init()) { if (!CanGateway_Start()) Serial.println("[E] CAN start fail"); }
    else Serial.println("[E] CAN init fail");
    {
        CanGatewayDiagnostics_t d = {};
        CanGateway_GetDiagnostics(&d);
        Serial.printf("[CAN-START t=%lu] install=%ld start=%ld state=%u\n",
                      (unsigned long)millis(), (long)d.twai_install_result,
                      (long)d.twai_start_result, (unsigned)d.gateway_state);
        s_prev_can_online = d.can_online;
        s_prev_stm_online = d.stm32_online;
        s_link_diag_initialized = true;
    }

    /* 3. Initialize and Start Wi-Fi SoftAP */
    if (WiFiManager_Init(nullptr, nullptr)) {
        if (WiFiManager_Start()) {
            Serial.printf("[INIT] Wi-Fi SoftAP '%s' active at %s\n",
                          WiFiManager_GetStatus().ssid,
                          WiFiManager_GetIP().toString().c_str());
        } else { Serial.println("[E] WiFi fail"); }
    }
    if (WebSocketServer_Init()) { if (!WebSocketServer_Start()) Serial.println("[E] WS fail"); }
    Serial.println("[RDY] DISARMED");
}

void loop()
{
    FlightRecorder_LoopBegin();
    uint32_t now = millis();

    /* 1. Process CAN Gateway (Heartbeat, RX drain, Bus-off alerts, Watchdog) */
    { FR_T0(); CanGateway_Process(now); FR_T1(FRF_CAN); }
    {
        const bool can_online = CanGateway_IsConnected();
        const bool stm32_online = CanGateway_IsTelemetryFresh();
        if (!s_link_diag_initialized || can_online != s_prev_can_online || stm32_online != s_prev_stm_online) {
            CanGatewayDiagnostics_t d = {};
            CanGateway_GetDiagnostics(&d);
            Serial.printf("[CAN-LINK-EDGE t=%lu] can=%u stm32=%u telemetry_age=%lu edge_count=%lu/%lu edge_tick=%lu/%lu\n",
                          (unsigned long)now, can_online ? 1U : 0U, stm32_online ? 1U : 0U,
                          (unsigned long)d.last_stm32_telemetry_age_ms,
                          (unsigned long)d.can_online_transition_count,
                          (unsigned long)d.stm32_online_transition_count,
                          (unsigned long)d.can_online_transition_tick_ms,
                          (unsigned long)d.stm32_online_transition_tick_ms);
            s_prev_can_online = can_online;
            s_prev_stm_online = stm32_online;
            s_link_diag_initialized = true;
        }
    }

    /* 2. Process Wi-Fi Manager (Station monitoring) */
    { FR_T0(); WiFiManager_Process(now); FR_T1(FRF_WIFI); }
    if (WiFiManager_TakeApDisruption()) WebSocketServer_OnApDisruption();

    /* 3. Process WebSocket Server (Client cleanup, Hold-to-drive, 20Hz Telemetry) */
    FlightRecorder_Poll(now);
    WebSocketServer_Process(now);
    WiFiManager_SetWebSocketClientCount(WebSocketServer_GetConnectedClients());
    WiFiManager_SetControlArmed(CommandParser_GetState().armed_session || CommandParser_GetState().arm_pending);

    /* 4. Periodic Serial Diagnostics (every 1000 ms) */
    /* 4. Periodic Serial Diagnostics (every 1000 ms).
     * Guard with availableForWrite(): the full burst ([DIAG] ~435 B + [CAN-DIAG2] ~593 B + [FR] ~40 B
     * + a possible [FIRST-DISARM] ~273 B) can reach ~1341 B. The guard must be >= the complete burst,
     * otherwise the tail of the burst blocks loopTask while the UART drains at 11520 B/s
     * (72 ms for an 829 B shortfall). Guard 1600 B keeps every accepted burst fully buffered.
     * CAN-LINK-EDGE stays outside the guard: rare, ~173 B, max 15 ms. A deferred burst is
     * re-attempted the next second; nothing is lost. */
    if ((now - s_last_diag_ms) >= 1000U) {
        s_last_diag_ms = now;
        if (Serial.availableForWrite() >= 1600) {
        const TelemetryData_t& tel = CanGateway_GetTelemetry();
        bool can_connected = CanGateway_IsConnected();
        uint32_t ws_clients = WebSocketServer_GetConnectedClients();
        uint32_t ctrl_id = CommandParser_GetControllerID();
        WebSocketDiagnostics_t ws_diag = {};
        WebSocketServer_GetDiagnostics(&ws_diag);

        Serial.printf("[DIAG %lu ms] CAN:%u WS:%lu ctrl:%lu PING rx/proc/lease/drop:%lu/%lu/%lu/%lu "
                      "REVOKE t/r/d/e/o:%lu/%lu/%lu/%lu/%lu qlat:%lu arm:%u/%u veh=%u fault=0x%02x status=%s last=%s\n",
                      (unsigned long)now, can_connected ? 1U : 0U, (unsigned long)ws_clients, (unsigned long)ctrl_id,
                      (unsigned long)ws_diag.ping_received, (unsigned long)ws_diag.ping_processed,
                      (unsigned long)ws_diag.ping_lease_renewed, (unsigned long)ws_diag.ping_queue_overflow,
                      (unsigned long)ws_diag.revoke_client_timeout, (unsigned long)ws_diag.revoke_release,
                      (unsigned long)ws_diag.revoke_disconnect, (unsigned long)ws_diag.revoke_ws_error,
                      (unsigned long)ws_diag.revoke_queue_overflow, (unsigned long)ws_diag.max_command_queue_latency_ms,
                      CommandParser_GetState().armed_session ? 1U : 0U, CommandParser_GetState().arm_pending ? 1U : 0U,
                      (unsigned)(tel.system.is_fresh && tel.system.vehicle_state_valid ? tel.system.vehicle_state : 0xFFU),
                      (unsigned)(tel.system.is_fresh ? tel.system.fault_flags : 0xFFU),
                      CommandParser_GetStatusError(), CommandParser_GetLastError());

        CanGatewayDiagnostics_t can_diag = {};
        CanGateway_GetDiagnostics(&can_diag);
        Serial.printf("[CAN-DIAG2 t=%lu] TX attempt/ok/fail=%lu/%lu/%lu HB try/enq/fail=%lu/%lu/%lu hbgap=%lu/%lu "
                      "TWAI txq/rxq=%lu/%lu txfail=%lu buserr=%lu RX=%lu/%lu/%lu/%lu/%lu age=%lu online=%u/%u "
                      "DISARM-CAN try/ok/fail=%lu/%lu/%lu last=%lu/result=%ld parser=%s ctrl=%lu armed=%u\n",
                      (unsigned long)now,
                      (unsigned long)can_diag.can_tx_attempt_count, (unsigned long)can_diag.can_tx_success_count,
                      (unsigned long)can_diag.can_tx_failure_count,
                      (unsigned long)can_diag.heartbeat_tx_attempts, (unsigned long)can_diag.heartbeat_tx_enqueued,
                      (unsigned long)can_diag.heartbeat_tx_failures,
                      (unsigned long)can_diag.heartbeat_last_interval_ms, (unsigned long)can_diag.heartbeat_max_interval_ms,
                      (unsigned long)can_diag.twai_status.msgs_to_tx, (unsigned long)can_diag.twai_status.msgs_to_rx,
                      (unsigned long)can_diag.twai_status.tx_failed_count, (unsigned long)can_diag.twai_status.bus_error_count,
                      (unsigned long)can_diag.rx_drive_200, (unsigned long)can_diag.rx_odom_201,
                      (unsigned long)can_diag.rx_system_202, (unsigned long)can_diag.rx_motion_203,
                      (unsigned long)can_diag.rx_unrecognized_or_invalid,
                      (unsigned long)can_diag.last_stm32_telemetry_age_ms,
                      can_diag.can_online ? 1U : 0U, can_diag.stm32_online ? 1U : 0U,
                      (unsigned long)can_diag.disarm_can_tx_attempt_count, (unsigned long)can_diag.disarm_can_tx_success_count,
                      (unsigned long)can_diag.disarm_can_tx_failure_count, (unsigned long)can_diag.last_disarm_can_tx_tick_ms,
                      (long)can_diag.last_disarm_can_tx_result,
                      CommandParser_GetStatusError(), (unsigned long)CommandParser_GetControllerID(),
                      CommandParser_GetState().armed_session ? 1U : 0U);
        FlightRecorder_PrintSummary();
        WebSocketFirstDisarm_t disarm = {};
        WebSocketServer_GetFirstDisarm(&disarm);
        if (disarm.seen && disarm.event_number != s_last_disarm_reported) {
            s_last_disarm_reported = disarm.event_number;
            Serial.printf("[FIRST-DISARM #%lu t=%lu] reason=%s source=ESP32 ctrl=%lu ws=%lu q=%lu/%lu qlat=%lu drive_age=%lu stm_fault=0x%02x backpressure=browser-only\n",
                          (unsigned long)disarm.event_number, (unsigned long)disarm.timestamp_ms, disarm.reason,
                          (unsigned long)disarm.controller_id, (unsigned long)disarm.ws_clients,
                          (unsigned long)disarm.command_queue_depth, (unsigned long)disarm.safety_queue_depth,
                          (unsigned long)disarm.max_queue_latency_ms, (unsigned long)disarm.last_drive_age_ms,
                          (unsigned)disarm.stm32_fault_flags);
        }
        } /* Serial.availableForWrite() >= 1600 */
    }

    /* Yield to FreeRTOS background scheduler */
    FlightRecorder_LoopEnd();
    delay(1);
}
