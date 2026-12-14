/**
  ******************************************************************************
  * @file    websocket_server.h
  * @brief   Asynchronous WebSocket & HTTP Server for Web Dashboard (Task 07)
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Operational Rules:
  * 1. Listens on ws://192.168.4.1/ws (Port 80).
  * 2. Broadcasts telemetry JSON at 20 Hz (50 ms) to connected clients.
  * 3. Disconnection of active controller triggers immediate fail-safe stop.
  * 4. Connection or reconnection NEVER auto-arms or auto-starts vehicle motion.
  * 5. Responds to Web client PING with PONG for latency measurement.
  *
  ******************************************************************************
  */

#pragma once

#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include "can_gateway/can_gateway.h"
#include "command/command_parser.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WS_TELEMETRY_PERIOD_MS    50U     /*!< 20 Hz telematics streaming */
#define WS_JSON_BUFFER_SIZE       1536U

typedef struct {
    uint32_t ping_received;
    uint32_t ping_processed;
    uint32_t ping_lease_renewed;
    uint32_t ping_queue_overflow;
    uint32_t claim_received;
    uint32_t claim_processed;
    uint32_t claim_accepted;
    uint32_t claim_rejected;
    uint32_t arm_received;
    uint32_t arm_queued;
    uint32_t arm_rejected;
    uint32_t disarm_received;
    uint32_t disarm_processed;
    uint32_t revoke_client_timeout;
    uint32_t revoke_release;
    uint32_t revoke_disconnect;
    uint32_t revoke_ws_error;
    uint32_t revoke_queue_overflow;
    uint32_t max_command_queue_latency_ms;
    uint32_t ws_connect_events;
    uint32_t ws_disconnect_events;
    uint32_t ws_error_events;
    uint32_t last_ws_event_tick_ms;
    uint32_t last_ws_event_client_id;
    uint32_t telemetry_schedule_ticks;
    uint32_t telemetry_format_success;
    uint32_t telemetry_format_failures;
    uint32_t telemetry_broadcast_calls;
    uint32_t telemetry_enqueued;
    uint32_t telemetry_partially_enqueued;
    uint32_t telemetry_discarded;
} WebSocketDiagnostics_t;

typedef struct {
    bool seen;
    uint32_t event_number;
    uint32_t timestamp_ms;
    uint32_t controller_id;
    uint32_t ws_clients;
    uint32_t command_queue_depth;
    uint32_t safety_queue_depth;
    uint32_t last_drive_age_ms;
    uint32_t max_queue_latency_ms;
    uint8_t stm32_fault_flags;
    char reason[32];
} WebSocketFirstDisarm_t;

/**
  * @brief  Initialize HTTP server and AsyncWebSocket peripheral.
  * @retval true on success.
  */
bool WebSocketServer_Init(void);

/**
  * @brief  Start listening for HTTP requests and WebSocket connections on Port 80.
  * @retval true on success.
  */
bool WebSocketServer_Start(void);

/**
  * @brief  Stop HTTP and WebSocket servers.
  */
void WebSocketServer_Stop(void);
void WebSocketServer_OnApDisruption(void);

/**
  * @brief  Periodic background process for client cleanup and 20 Hz telemetry broadcast.
  * @param  current_time_ms System timestamp in ms.
  */
void WebSocketServer_Process(uint32_t current_time_ms);

/**
  * @brief  Get number of currently connected WebSocket clients.
  * @retval Client count.
  */
uint32_t WebSocketServer_GetConnectedClients(void);

/** Snapshot bounded WebSocket diagnostics; counters are reported periodically by main(). */
void WebSocketServer_GetDiagnostics(WebSocketDiagnostics_t* out);
void WebSocketServer_GetFirstDisarm(WebSocketFirstDisarm_t* out);

/**
  * @brief  Format CAN telemetry into standard Web Dashboard JSON packet.
  * @param  tel Read-only reference to CAN TelemetryData_t.
  * @param  out_json Buffer to store JSON string.
  * @param  max_len Size of out_json buffer.
  * @param  current_time_ms SysTick timestamp.
  * @retval Length of written JSON string.
  */
size_t WebSocketServer_FormatTelemetryJSON(const TelemetryData_t& tel, char* out_json, size_t max_len, uint32_t current_time_ms);

#ifdef __cplusplus
}
#endif
