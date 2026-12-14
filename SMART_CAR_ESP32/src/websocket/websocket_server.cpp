/** Task 08: callbacks only enqueue; all controller/CAN state belongs to loop(). */
#include "../../../shared/velocity_envelope.h"
#include "websocket/websocket_server.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <stdarg.h>
#include <atomic>
#include "websocket/dashboard_asset.h"
#include "diag/flight_recorder.h"

static AsyncWebServer s_http_server(80);
static AsyncWebSocket s_ws_server("/ws");
enum WsDisconnectReason : uint8_t { WS_DISCONNECT_EVENT, WS_ERROR_EVENT };
struct WsEvent { uint32_t client_id, received_ms; bool disconnect; uint8_t disconnect_reason; ParsedCommand_t command; };
static StaticQueue_t s_command_queue_struct, s_safety_queue_struct;
static uint8_t s_command_storage[16 * sizeof(WsEvent)], s_safety_storage[8 * sizeof(WsEvent)];
static QueueHandle_t s_commands, s_safety;
static std::atomic<bool> s_overflow(false);
static std::atomic<uint32_t> s_ping_received(0), s_ping_processed(0), s_ping_lease_renewed(0);
static std::atomic<uint32_t> s_ping_queue_overflow(0), s_claim_received(0), s_claim_processed(0);
static std::atomic<uint32_t> s_claim_accepted(0), s_claim_rejected(0);
static std::atomic<uint32_t> s_arm_received(0), s_arm_queued(0), s_arm_rejected(0);
static std::atomic<uint32_t> s_disarm_received(0), s_disarm_processed(0);
static std::atomic<uint32_t> s_max_command_queue_latency_ms(0);
static std::atomic<uint32_t> s_ws_connect_events(0), s_ws_disconnect_events(0), s_ws_error_events(0);
static std::atomic<uint32_t> s_last_ws_event_tick_ms(0), s_last_ws_event_client_id(0);
static std::atomic<uint32_t> s_telemetry_schedule_ticks(0), s_telemetry_format_success(0);
static std::atomic<uint32_t> s_telemetry_format_failures(0), s_telemetry_broadcast_calls(0);
static std::atomic<uint32_t> s_telemetry_enqueued(0), s_telemetry_partially_enqueued(0), s_telemetry_discarded(0);
static WebSocketFirstDisarm_t s_first_disarm = {};
static bool s_last_observed_armed = false;
static uint32_t s_disarm_event_number = 0;
static uint32_t s_last_telemetry_broadcast_ms;
static char s_telemetry_json_buf[WS_JSON_BUFFER_SIZE];

// Callback and loop timestamps can straddle a tick boundary. Treat an
// implausible future timestamp as zero age; uint32_t wrap remains valid.
static uint32_t queue_age_ms(uint32_t now, uint32_t received)
{
    const uint32_t age = now - received;
    return age <= 0x7fffffffUL ? age : 0U;
}

static void observe_disarm(bool was_armed, uint32_t old_controller, const char* reason, uint32_t now)
{
    const bool armed = CommandParser_GetState().armed_session;
    if (armed && !s_last_observed_armed) s_first_disarm = {};
    s_last_observed_armed = armed;
    if (!was_armed || armed || s_first_disarm.seen) return;
    s_first_disarm.seen = true;
    s_first_disarm.event_number = ++s_disarm_event_number;
    s_first_disarm.timestamp_ms = now;
    s_first_disarm.controller_id = old_controller;
    s_first_disarm.ws_clients = s_ws_server.count();
    s_first_disarm.command_queue_depth = s_commands ? uxQueueMessagesWaiting(s_commands) : 0;
    s_first_disarm.safety_queue_depth = s_safety ? uxQueueMessagesWaiting(s_safety) : 0;
    s_first_disarm.max_queue_latency_ms = s_max_command_queue_latency_ms.load(std::memory_order_relaxed);
    const ControllerState_t& state = CommandParser_GetState();
    s_first_disarm.last_drive_age_ms = queue_age_ms(now, state.last_command_time_ms);
    const TelemetryData_t& tel = CanGateway_GetTelemetry();
    s_first_disarm.stm32_fault_flags = tel.system.is_fresh ? tel.system.fault_flags : 0xffU;
    snprintf(s_first_disarm.reason, sizeof(s_first_disarm.reason), "%s", reason ? reason : "UNKNOWN");
}

/* Reasons are mostly internal tokens, but error_msg can embed client-supplied text (e.g. "Unknown direction: %s").
 * Escape '"', '\\' and control characters so the reply is always valid JSON. */
static void json_escape(char* dst, size_t cap, const char* src)
{
    size_t n = 0;
    for (; src && *src && n + 2 < cap; ++src) {
        const unsigned char ch = (unsigned char)*src;
        if (ch == '"' || ch == '\\') { dst[n++] = '\\'; dst[n++] = (char)ch; }
        else if (ch < 0x20U) { dst[n++] = ' '; }
        else dst[n++] = (char)ch;
    }
    dst[n] = 0;
}

/* Reasons/types are internal ASCII tokens (no quotes/backslashes), so a fixed snprintf is safe and
 * much smaller than an ArduinoJson document. */
static void reply(uint32_t client_id, const char* type, const char* reason, uint32_t seq = 0, uint8_t speed_req_id = 0)
{
    char esc[72], json[224];
    json_escape(esc, sizeof(esc), reason);
    if (speed_req_id != 0U) {
        snprintf(json, sizeof(json), "{\"type\":\"%s\",\"reason\":\"%s\",\"seq\":%lu,\"speed_req_id\":%u,\"clientId\":%lu,\"controller_id\":%lu}",
                 type, esc, (unsigned long)seq, (unsigned)speed_req_id, (unsigned long)client_id,
                 (unsigned long)CommandParser_GetControllerID());
    } else {
        snprintf(json, sizeof(json), "{\"type\":\"%s\",\"reason\":\"%s\",\"seq\":%lu,\"clientId\":%lu,\"controller_id\":%lu}",
                 type, esc, (unsigned long)seq, (unsigned long)client_id,
                 (unsigned long)CommandParser_GetControllerID());
    }
    (void)s_ws_server.text(client_id, json);
}

static void onWsEvent(AsyncWebSocket*, AsyncWebSocketClient* client,
                      AwsEventType type, void* arg, uint8_t* data, size_t len)
{
    if (type == WS_EVT_CONNECT) {
        s_ws_connect_events.fetch_add(1, std::memory_order_relaxed);
        s_last_ws_event_tick_ms.store(millis(), std::memory_order_relaxed);
        s_last_ws_event_client_id.store(client->id(), std::memory_order_relaxed);
        // No controller-state reads on this asynchronous task.
        char greet[96]; snprintf(greet, sizeof(greet), "{\"type\":\"CONN_STATUS\",\"status\":\"CONNECTED\",\"clientId\":%lu}", (unsigned long)client->id());
        client->text(greet);
    } else if (type == WS_EVT_DISCONNECT || type == WS_EVT_ERROR) {
        (type == WS_EVT_ERROR ? s_ws_error_events : s_ws_disconnect_events).fetch_add(1, std::memory_order_relaxed);
        s_last_ws_event_tick_ms.store(millis(), std::memory_order_relaxed);
        s_last_ws_event_client_id.store(client->id(), std::memory_order_relaxed);
        WsEvent e = {}; e.client_id = client->id(); e.disconnect = true;
        e.disconnect_reason = type == WS_EVT_ERROR ? WS_ERROR_EVENT : WS_DISCONNECT_EVENT;
        if (xQueueSend(s_safety, &e, 0) != pdTRUE) s_overflow.store(true);
    } else if (type == WS_EVT_DATA) {
        AwsFrameInfo* info = (AwsFrameInfo*)arg;
        if (!info || !info->final || info->index != 0 || info->len != len || info->opcode != WS_TEXT || len > CMD_MAX_PAYLOAD_LEN) {
            // Partial, binary and oversized frames never renew a watchdog.
            client->text("{\"type\":\"ERROR\",\"reason\":\"INVALID_FRAME_OR_SIZE\"}"); return;
        }
        WsEvent e = {}; e.client_id = client->id(); e.received_ms = millis();
        if (!CommandParser_ParseJSON((const char*)data, len, client->id(), &e.command)) {
            char esc[72], buf[128]; json_escape(esc, sizeof(esc), e.command.error_msg);
            snprintf(buf, sizeof(buf), "{\"type\":\"ERROR\",\"reason\":\"%s\"}", esc);
            client->text(buf); return;
        }
        if (e.command.type == CMD_TYPE_DRIVE || e.command.type == CMD_TYPE_STOP) FlightRecorder_NoteWsRx(e.received_ms);
        if (e.command.type == CMD_TYPE_PING) s_ping_received.fetch_add(1, std::memory_order_relaxed);
        if (e.command.type == CMD_TYPE_CLAIM_CONTROL) s_claim_received.fetch_add(1, std::memory_order_relaxed);
        if (e.command.type == CMD_TYPE_ARM) s_arm_received.fetch_add(1, std::memory_order_relaxed);
        if (e.command.type == CMD_TYPE_DISARM) s_disarm_received.fetch_add(1, std::memory_order_relaxed);
        bool safety = e.command.type == CMD_TYPE_ESTOP || e.command.type == CMD_TYPE_STOP ||
                      e.command.type == CMD_TYPE_DISARM || e.command.type == CMD_TYPE_RELEASE_CONTROL;
        if (xQueueSend(safety ? s_safety : s_commands, &e, 0) != pdTRUE) {
            s_overflow.store(true);
            if (e.command.type == CMD_TYPE_PING) s_ping_queue_overflow.fetch_add(1, std::memory_order_relaxed);
            client->text("{\"type\":\"REJECT\",\"reason\":\"SERVER_QUEUE_OVERFLOW\"}");
        }
    }
}

static bool isDashboardApClient(AsyncWebServerRequest* request)
{
    const auto local = request->client()->localIP();
    const auto peer = request->client()->remoteIP();
    return local[0] == 192 && local[1] == 168 && local[2] == 4 && local[3] == 1 &&
        peer[0] == 192 && peer[1] == 168 && peer[2] == 4 && peer[3] > 1 && peer[3] < 255;
}

void WebSocketServer_OnApDisruption(void)
{
    if (!s_commands || !s_safety) return;
    xQueueReset(s_commands);
    const uint32_t owner = CommandParser_GetControllerID();
    if (owner) CommandParser_RevokeController(owner, CONTROLLER_REVOKE_DISCONNECT);
    s_ws_server.closeAll();
}

bool WebSocketServer_Init(void)
{
    s_commands = xQueueCreateStatic(16, sizeof(WsEvent), s_command_storage, &s_command_queue_struct);
    s_safety = xQueueCreateStatic(8, sizeof(WsEvent), s_safety_storage, &s_safety_queue_struct);
    if (!s_commands || !s_safety) return false;
    s_ping_received.store(0); s_ping_processed.store(0); s_ping_lease_renewed.store(0);
    s_ping_queue_overflow.store(0); s_claim_received.store(0); s_claim_processed.store(0);
    s_claim_accepted.store(0); s_claim_rejected.store(0);
    s_arm_received.store(0); s_arm_queued.store(0); s_arm_rejected.store(0);
    s_disarm_received.store(0); s_disarm_processed.store(0);
    s_max_command_queue_latency_ms.store(0);
    s_ws_connect_events.store(0); s_ws_disconnect_events.store(0); s_ws_error_events.store(0);
    s_last_ws_event_tick_ms.store(0); s_last_ws_event_client_id.store(0);
    s_telemetry_schedule_ticks.store(0); s_telemetry_format_success.store(0);
    s_telemetry_format_failures.store(0); s_telemetry_broadcast_calls.store(0);
    s_telemetry_enqueued.store(0); s_telemetry_partially_enqueued.store(0); s_telemetry_discarded.store(0);
    s_first_disarm = {};
    s_last_observed_armed = false;
    s_disarm_event_number = 0;
    s_http_server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
        AsyncWebServerResponse* response = request->beginResponse(200, "text/html; charset=utf-8", DASHBOARD_GZIP, sizeof(DASHBOARD_GZIP));
        response->addHeader("Content-Encoding", "gzip"); response->addHeader("Cache-Control", "no-store");
        request->send(response);
    }).setFilter(isDashboardApClient);
    s_http_server.on("/api/arm-events", HTTP_GET, [](AsyncWebServerRequest* request) {
        static char arm_json[2048];
        const size_t n = CommandParser_FormatArmEventsJSON(arm_json, sizeof(arm_json), millis());
        AsyncWebServerResponse* response = request->beginResponse(200, "application/json", n ? arm_json : "{}");
        response->addHeader("Cache-Control", "no-store");
        request->send(response);
    }).setFilter(isDashboardApClient);
    s_ws_server.setFilter([](AsyncWebServerRequest* request) {
        if (!isDashboardApClient(request)) return false;
        const auto* origin = request->getHeader("Origin");
        return !origin || origin->value() == "http://192.168.4.1" ||
            origin->value() == "http://192.168.4.1:80";
    });
    s_ws_server.onEvent(onWsEvent); s_http_server.addHandler(&s_ws_server); return true;
}
bool WebSocketServer_Start(void) { s_http_server.begin(); return true; }
void WebSocketServer_Stop(void) { CommandParser_CancelMotion(); s_ws_server.closeAll(); s_http_server.end(); }
uint32_t WebSocketServer_GetConnectedClients(void) { return s_ws_server.count(); }

void WebSocketServer_GetDiagnostics(WebSocketDiagnostics_t* out)
{
    if (!out) return;
    out->ping_received = s_ping_received.load(std::memory_order_relaxed);
    out->ping_processed = s_ping_processed.load(std::memory_order_relaxed);
    out->ping_lease_renewed = s_ping_lease_renewed.load(std::memory_order_relaxed);
    out->ping_queue_overflow = s_ping_queue_overflow.load(std::memory_order_relaxed);
    out->claim_received = s_claim_received.load(std::memory_order_relaxed);
    out->claim_processed = s_claim_processed.load(std::memory_order_relaxed);
    out->claim_accepted = s_claim_accepted.load(std::memory_order_relaxed);
    out->claim_rejected = s_claim_rejected.load(std::memory_order_relaxed);
    out->arm_received = s_arm_received.load(std::memory_order_relaxed);
    out->arm_queued = s_arm_queued.load(std::memory_order_relaxed);
    out->arm_rejected = s_arm_rejected.load(std::memory_order_relaxed);
    out->disarm_received = s_disarm_received.load(std::memory_order_relaxed);
    out->disarm_processed = s_disarm_processed.load(std::memory_order_relaxed);
    out->max_command_queue_latency_ms = s_max_command_queue_latency_ms.load(std::memory_order_relaxed);
    out->ws_connect_events = s_ws_connect_events.load(std::memory_order_relaxed);
    out->ws_disconnect_events = s_ws_disconnect_events.load(std::memory_order_relaxed);
    out->ws_error_events = s_ws_error_events.load(std::memory_order_relaxed);
    out->last_ws_event_tick_ms = s_last_ws_event_tick_ms.load(std::memory_order_relaxed);
    out->last_ws_event_client_id = s_last_ws_event_client_id.load(std::memory_order_relaxed);
    out->telemetry_schedule_ticks = s_telemetry_schedule_ticks.load(std::memory_order_relaxed);
    out->telemetry_format_success = s_telemetry_format_success.load(std::memory_order_relaxed);
    out->telemetry_format_failures = s_telemetry_format_failures.load(std::memory_order_relaxed);
    out->telemetry_broadcast_calls = s_telemetry_broadcast_calls.load(std::memory_order_relaxed);
    out->telemetry_enqueued = s_telemetry_enqueued.load(std::memory_order_relaxed);
    out->telemetry_partially_enqueued = s_telemetry_partially_enqueued.load(std::memory_order_relaxed);
    out->telemetry_discarded = s_telemetry_discarded.load(std::memory_order_relaxed);
    ControllerDiagnostics_t ownership = {};
    CommandParser_GetDiagnostics(&ownership);
    out->revoke_client_timeout = ownership.revoke_count[CONTROLLER_REVOKE_CLIENT_TIMEOUT];
    out->revoke_release = ownership.revoke_count[CONTROLLER_REVOKE_RELEASE];
    out->revoke_disconnect = ownership.revoke_count[CONTROLLER_REVOKE_DISCONNECT];
    out->revoke_ws_error = ownership.revoke_count[CONTROLLER_REVOKE_WS_ERROR];
    out->revoke_queue_overflow = ownership.revoke_count[CONTROLLER_REVOKE_QUEUE_OVERFLOW];
}
void WebSocketServer_GetFirstDisarm(WebSocketFirstDisarm_t* out) { if (out) *out = s_first_disarm; }

static void dispatch(const WsEvent& e, uint32_t now)
{
    if (e.disconnect) {
        const bool was_armed = CommandParser_GetState().armed_session;
        const uint32_t old_controller = CommandParser_GetControllerID();
        CommandParser_RevokeController(e.client_id, e.disconnect_reason == WS_ERROR_EVENT ?
            CONTROLLER_REVOKE_WS_ERROR : CONTROLLER_REVOKE_DISCONNECT);
        observe_disarm(was_armed, old_controller, e.disconnect_reason == WS_ERROR_EVENT ? "WS_ERROR" : "WS_DISCONNECT", millis());
        return;
    }
    if (!s_ws_server.client(e.client_id)) return; // Removed client can never replay an enqueued command.
    // `now` was sampled at loop entry and can predate this async callback. Read
    // the clock again, then guard the subtraction against a tick-boundary skew.
    const uint32_t queue_latency_ms = queue_age_ms(millis(), e.received_ms);
    uint32_t observed_max = s_max_command_queue_latency_ms.load(std::memory_order_relaxed);
    if (e.command.type == CMD_TYPE_DRIVE || e.command.type == CMD_TYPE_STOP || e.command.type == CMD_TYPE_ARM)
        FlightRecorder_Rec(FR_DEQ, (uint8_t)e.command.type, queue_latency_ms > 65535U ? 65535U : (uint16_t)queue_latency_ms, e.command.sequence_num, e.received_ms);
    while (queue_latency_ms > observed_max &&
           !s_max_command_queue_latency_ms.compare_exchange_weak(observed_max, queue_latency_ms, std::memory_order_relaxed)) {}
    // CLAIM is non-actuating, so tolerate ordinary scheduling delay beyond the
    // 150 ms motion-command lifetime. Still reject a claim older than a lease.
    if (e.command.type == CMD_TYPE_CLAIM_CONTROL && queue_latency_ms >= 350U) {
        s_claim_processed.fetch_add(1, std::memory_order_relaxed);
        s_claim_rejected.fetch_add(1, std::memory_order_relaxed);
        reply(e.client_id, "REJECT", "COMMAND_EXPIRED", e.command.sequence_num); return;
    }
    if (queue_latency_ms >= CMD_HOLD_TO_DRIVE_TIMEOUT_MS &&
        e.command.type != CMD_TYPE_PING && e.command.type != CMD_TYPE_CLAIM_CONTROL &&
        e.command.type != CMD_TYPE_STOP && e.command.type != CMD_TYPE_ESTOP && e.command.type != CMD_TYPE_DISARM) {
        if (CommandParser_HasControl(e.client_id) && e.command.type == CMD_TYPE_DRIVE) {
            const bool voice_was_active = CommandParser_GetState().voice_motion_active;
            CommandParser_StopMotionKeepArmed();
            if (voice_was_active) xQueueReset(s_commands);
        }
        reply(e.client_id, "REJECT", "COMMAND_EXPIRED", e.command.sequence_num); return;
    }
    if (e.command.type == CMD_TYPE_PING) {
        const bool was_controller = CommandParser_HasControl(e.client_id);
        s_ping_processed.fetch_add(1, std::memory_order_relaxed);
        char buf[96]; snprintf(buf, sizeof(buf), "{\"type\":\"PONG\",\"tick\":%lu}", (unsigned long)e.command.ping_tick);
        (void)s_ws_server.text(e.client_id, buf);
        // The lease reflects when the PING arrived, not when a backlog was drained.
        const ControllerState_t& state = CommandParser_GetState();
        const bool arrived_before_expiry = was_controller &&
            (uint32_t)(e.received_ms - state.last_client_activity_ms) < 350U;
        if (!was_controller || arrived_before_expiry) {
            (void)CommandParser_Execute(&e.command, e.received_ms);
            if (arrived_before_expiry) s_ping_lease_renewed.fetch_add(1, std::memory_order_relaxed);
        }
        return;
    }
    // Ownership begins when the explicit claim is processed, not while it was
    // waiting in the queue; do not consume its lease during scheduler delay.
    const uint32_t command_time = e.command.type == CMD_TYPE_CLAIM_CONTROL ? millis() : e.received_ms;
    const bool was_armed = CommandParser_GetState().armed_session;
    const uint32_t old_controller = CommandParser_GetControllerID();
    const bool voice_was_active = CommandParser_GetState().voice_motion_active;
    bool ok = CommandParser_Execute(&e.command, command_time);
    if (voice_was_active && !CommandParser_GetState().voice_motion_active) xQueueReset(s_commands);
    observe_disarm(was_armed, old_controller,
        e.command.type == CMD_TYPE_DISARM ? "WEB_DISARM" : e.command.type == CMD_TYPE_ESTOP ? "ESTOP" :
        e.command.type == CMD_TYPE_RELEASE_CONTROL ? "RELEASE_CONTROL" :
        !ok ? CommandParser_GetLastError() : "COMMAND", millis());
    if (e.command.type == CMD_TYPE_ARM) (ok ? s_arm_queued : s_arm_rejected).fetch_add(1, std::memory_order_relaxed);
    if (e.command.type == CMD_TYPE_DISARM) s_disarm_processed.fetch_add(1, std::memory_order_relaxed);
    if (e.command.type == CMD_TYPE_CLAIM_CONTROL) {
        s_claim_processed.fetch_add(1, std::memory_order_relaxed);
        (ok ? s_claim_accepted : s_claim_rejected).fetch_add(1, std::memory_order_relaxed);
    }
    if (e.command.type != CMD_TYPE_PING) {
        const char* ack_reason = e.command.type == CMD_TYPE_ARM ? "ARM_PENDING" :
            e.command.type == CMD_TYPE_DISTANCE_RUN ? "ESP32_QUEUED_STM32_PENDING" :
            e.command.type == CMD_TYPE_DISTANCE_UPDATE_SPEED ? "ESP32_CAN_TX_STM32_PENDING" : "ACCEPTED";
        const uint8_t req_id = (ok && e.command.type == CMD_TYPE_DISTANCE_UPDATE_SPEED)
            ? CommandParser_GetState().motion_speed_req_id : 0U;
        reply(e.client_id, ok ? "ACK" : "REJECT", ok ? ack_reason : CommandParser_GetLastError(), e.command.sequence_num, req_id);
    }
}
void WebSocketServer_Process(uint32_t now)
{
    { FR_T0(); s_ws_server.cleanupClients(); FR_T1(FRF_WS); }
    if (s_overflow.exchange(false)) {
        const bool was_armed = CommandParser_GetState().armed_session;
        const uint32_t old_controller = CommandParser_GetControllerID();
        xQueueReset(s_commands); xQueueReset(s_safety);
        CommandParser_RevokeController(CommandParser_GetControllerID(), CONTROLLER_REVOKE_QUEUE_OVERFLOW);
        CommandParser_CancelMotion();
        observe_disarm(was_armed, old_controller, "WS_QUEUE_OVERFLOW", now);
    }
    WsEvent e;
    while (xQueueReceive(s_safety, &e, 0) == pdTRUE) {
        // Safety barrier drops pending motion/ARM predating STOP/disconnect.
        xQueueReset(s_commands); dispatch(e, now);
    }
    { FR_T0(); for (int n = 0; n < 16 && xQueueReceive(s_commands, &e, 0) == pdTRUE; ++n) dispatch(e, now); FR_T1(FRF_WS); }
    const bool was_armed = CommandParser_GetState().armed_session;
    const uint32_t old_controller = CommandParser_GetControllerID();
    const bool voice_was_active = CommandParser_GetState().voice_motion_active;
    { FR_T0(); CommandParser_Process(now); FR_T1(FRF_PARSER); }
    if (voice_was_active && !CommandParser_GetState().voice_motion_active) xQueueReset(s_commands);
    observe_disarm(was_armed, old_controller, CommandParser_GetStatusError(), now);
    if (now - s_last_telemetry_broadcast_ms >= WS_TELEMETRY_PERIOD_MS) {
        s_last_telemetry_broadcast_ms = now;
        if (s_ws_server.count()) {
            s_telemetry_schedule_ticks.fetch_add(1, std::memory_order_relaxed);
            FR_T0();
            const size_t len = WebSocketServer_FormatTelemetryJSON(CanGateway_GetTelemetry(), s_telemetry_json_buf, sizeof(s_telemetry_json_buf), now);
            FR_T1(FRF_TEL);
            if (len) {
                s_telemetry_format_success.fetch_add(1, std::memory_order_relaxed);
                s_telemetry_broadcast_calls.fetch_add(1, std::memory_order_relaxed);
                FR_T0();
                const AsyncWebSocket::SendStatus send_status = s_ws_server.textAll(s_telemetry_json_buf);
                FR_T1(FRF_TEXTALL);
                if (send_status == AsyncWebSocket::ENQUEUED) s_telemetry_enqueued.fetch_add(1, std::memory_order_relaxed);
                else if (send_status == AsyncWebSocket::PARTIALLY_ENQUEUED) s_telemetry_partially_enqueued.fetch_add(1, std::memory_order_relaxed);
                else s_telemetry_discarded.fetch_add(1, std::memory_order_relaxed);
            } else s_telemetry_format_failures.fetch_add(1, std::memory_order_relaxed);
        }
    }
}

size_t WebSocketServer_FormatTelemetryJSON(const TelemetryData_t& tel, char* out, size_t max_len, uint32_t now)
{
    if (!out || max_len < 8U) return 0;
    /* Compact bounded appender: one pass, no dynamic allocation, no ArduinoJson tree.
     * Preserves the exact field set, order, names and types of the previous ArduinoJson
     * document so the Web Dashboard and Android APK stay compatible. */
    struct Jw { char* p; size_t left; bool bad;
        void s(const char* k, const char* v) { if (!bad) { int n = snprintf(p, left, "\"%s\":\"%s\",", k, v ? v : ""); if (n < 0 || (size_t)n >= left) bad = true; else { p += n; left -= n; } } }
        void u(const char* k, unsigned long v) { if (!bad) { int n = snprintf(p, left, "\"%s\":%lu,", k, v); if (n < 0 || (size_t)n >= left) bad = true; else { p += n; left -= n; } } }
        void i(const char* k, long v) { if (!bad) { int n = snprintf(p, left, "\"%s\":%ld,", k, v); if (n < 0 || (size_t)n >= left) bad = true; else { p += n; left -= n; } } }
        void f(const char* k, double v) { if (!bad) { int n = snprintf(p, left, "\"%s\":%.3f,", k, v); if (n < 0 || (size_t)n >= left) bad = true; else { p += n; left -= n; } } }
        void b(const char* k, bool v) { if (!bad) { int n = snprintf(p, left, "\"%s\":%s,", k, v ? "true" : "false"); if (n < 0 || (size_t)n >= left) bad = true; else { p += n; left -= n; } } }
        void nul(const char* k) { if (!bad) { int n = snprintf(p, left, "\"%s\":null,", k); if (n < 0 || (size_t)n >= left) bad = true; else { p += n; left -= n; } } }
    } w = { out, max_len, false };
    bool drive = tel.drive.is_fresh && now - tel.drive.last_rx_tick_ms <= CAN_GW_TEL_DRIVE_TIMEOUT_MS;
    bool odom = tel.odom.is_fresh && now - tel.odom.last_rx_tick_ms <= CAN_GW_TEL_ODOM_TIMEOUT_MS;
    bool system = tel.system.is_fresh && now - tel.system.last_rx_tick_ms <= CAN_GW_TEL_SYSTEM_TIMEOUT_MS;
    /* leading '{' */
    if (max_len < 2U) return 0;
    *w.p++ = '{'; w.left--;
    w.s("type", "TELEMETRY");
    w.b("drive_fresh", drive); w.b("odom_fresh", odom); w.b("system_fresh", system);
    if (drive) {
        w.f("speed_mps", (double)tel.drive.wheel_speed_mms / 1000.0);
        w.i("rpm", tel.drive.motor_rpm);
        w.i("steer_cmd_ddeg", tel.drive.commanded_steer_ddeg);
        w.u("active_duty", tel.drive.active_duty);
    } else { w.nul("speed_mps"); w.nul("rpm"); w.nul("steer_cmd_ddeg"); w.nul("active_duty"); }
    if (odom) {
        w.f("distance_m", (double)tel.odom.total_distance_mm / 1000.0);
        w.i("encoder_ticks", tel.odom.last_encoder_delta);
        w.u("calib_status", tel.odom.calib_status);
        const bool engineering = VelocityEngineering_Status(tel.odom.calib_status);
        const bool nominal = VelocityNominal_Status(tel.odom.calib_status);
        if (engineering || nominal || (tel.odom.calib_status & VELOCITY_READY_MASK) == VELOCITY_READY_MASK) {
            w.u("vel_fwd", VelocityEnvelope_Advertised(engineering ? VelocityEngineering_Limits(2U) : VelocityEnvelope_Limits(2U), tel.odom.calib_status));
            w.u("vel_rev", VelocityEnvelope_Advertised(engineering ? VelocityEngineering_Limits(1U) : VelocityEnvelope_Limits(1U), tel.odom.calib_status));
        }
        w.b("is_stationary", tel.odom.is_stationary);
    } else { w.nul("distance_m"); w.nul("encoder_ticks"); w.nul("calib_status"); w.nul("is_stationary"); }
    static const char* const motors[] = {"UNINIT", "COAST", "BRAKE", "FORWARD", "REVERSE", "DWELL", "ERROR"};
    static const char* const servos[] = {"UNINIT", "DISABLED", "ENABLED", "ERROR"};
    static const char* const vehicles[] = {"INIT", "DISARMED", "READY", "MANUAL_FORWARD", "MANUAL_REVERSE", "MANUAL_STOP", "FAULT", "ESTOP"};
    w.s("motor_state", system && tel.system.motor_state < 7 ? motors[tel.system.motor_state] : "STALE");
    w.s("servo_state", system && tel.system.servo_state < 4 ? servos[tel.system.servo_state] : "STALE");
    w.s("vehicle_state", system && tel.system.vehicle_state_valid ? vehicles[tel.system.vehicle_state] : "UNKNOWN");
    w.u("fault_flags", system ? tel.system.fault_flags : 0);
    if (system) w.u("system_counter", tel.system.rolling_counter);
    else w.nul("system_counter");
    const bool battery = system && tel.system.is_battery_valid;
    w.b("battery_valid", battery);
    if (battery) w.f("battery_v", (double)tel.system.battery_mv / 1000.0); /* No invented SOC estimate. */
    else w.nul("battery_v");
    w.nul("battery_pct");
    w.u("can_status", CanGateway_IsConnected() ? 1U : 0U);
    w.u("can_link_state", system ? tel.system.stm32_link_state : 0U);
    w.u("stm32_status", CanGateway_IsTelemetryFresh() ? 1U : 0U);
    w.b("is_armed", CanGateway_IsSTM32Armed());
    w.b("is_estop", CanGateway_IsSTM32EStopped());
    w.u("controller_id", CommandParser_GetControllerID());
    w.b("arm_pending", CommandParser_GetState().arm_pending);
    w.b("control_armed", CommandParser_GetState().armed_session);
    {   /* status error is an internal ASCII token; escape defensively */
        char esc[72]; json_escape(esc, sizeof(esc), CommandParser_GetStatusError());
        w.s("last_error", esc);
    }
    static const char* const motion_states[] = {"IDLE", "ACCEPTED", "RUNNING", "COMPLETED", "CANCELLED", "FAULT", "REJECTED"};
    const bool motion_fresh = tel.motion.is_fresh && now - tel.motion.last_rx_tick_ms <= CAN_GW_MOTION_STATUS_TIMEOUT_MS;
    w.s("motion_status_source", motion_fresh ? "STM32" : "STALE");
    w.b("motion_status_fresh", motion_fresh);
    w.u("motion_sequence", tel.motion.sequence);
    w.s("motion_state", motion_fresh && (unsigned)tel.motion.state < (sizeof(motion_states) / sizeof(motion_states[0])) ? motion_states[(unsigned)tel.motion.state] : "STALE");
    w.u("motion_reason", tel.motion.reason);
    w.u("motion_progress_permille", tel.motion.progress_permille);
    w.i("motion_speed_mms", tel.motion.measured_speed_mms);
    static const char* const speed_results[] = {"BASELINE", "ACCEPTED", "REJECTED"};
    static const char* const speed_rejects[] = {"NONE", "NOT_ACTIVE", "SEQ_MISMATCH", "CUTOFF_LATCHED", "INVALID_PARAM", "STOPPING_BOUNDARY", "NOT_CALIBRATED"};
    const bool mspd_fresh = tel.motion_speed.is_fresh && now - tel.motion_speed.last_rx_tick_ms <= CAN_GW_MOTION_STATUS_TIMEOUT_MS;
    w.b("motion_speed_fresh", mspd_fresh);
    w.u("motion_speed_seq", tel.motion_speed.sequence);
    w.u("motion_speed_req_id", tel.motion_speed.speed_req_id);
    w.s("motion_speed_result", mspd_fresh && tel.motion_speed.result <= 2U ? speed_results[tel.motion_speed.result] : "STALE");
    w.b("motion_speed_cutoff", mspd_fresh && tel.motion_speed.cutoff_latched);
    w.s("motion_speed_reject_reason", mspd_fresh && tel.motion_speed.reject_reason <= 6U ? speed_rejects[tel.motion_speed.reject_reason] : "NONE");
    w.s("motion_active_mode", mspd_fresh ? (tel.motion_speed.active_mode == 1U ? "PWM" : "VELOCITY") : "STALE");
    w.u("motion_active_target", mspd_fresh ? tel.motion_speed.active_target : 0U);
    w.u("timestamp", now);
    if (w.bad || w.left < 2U) return 0;
    /* strip trailing ',' then close */
    if (w.p > out + 1 && w.p[-1] == ',') w.p--;
    *w.p++ = '}';
    return (size_t)(w.p - out);
}
