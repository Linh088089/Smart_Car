/**
  ******************************************************************************
  * @file    wifi_manager.cpp
  * @brief   Wi-Fi SoftAP and Network Management Implementation (Task 07)
  ******************************************************************************
  */

#include "wifi/wifi_manager.h"
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <atomic>

#if !__has_include("wifi_ap.local.h")
#error "Copy wifi_ap.example.h to wifi_ap.local.h and set a private SoftAP password."
#else
#include "wifi_ap.local.h"
static_assert(sizeof(SMART_CAR_AP_PASSWORD) >= 9 && sizeof(SMART_CAR_AP_PASSWORD) <= 64,
              "SMART_CAR_AP_PASSWORD must contain 8 to 63 bytes.");
#endif

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#define SMARTCAR_STA_CONFIGURED 1
#else
#define SMARTCAR_STA_CONFIGURED 0
#endif

enum WifiEventKind : uint8_t { WIFI_DIAG_STA_CONNECT, WIFI_DIAG_STA_DISCONNECT, WIFI_DIAG_AP_START, WIFI_DIAG_AP_STOP };

typedef struct {
    uint32_t tick_ms;
    uint8_t connected;
    uint8_t mac[6];
    uint8_t aid;
    uint16_t reason;
    uint8_t kind;
} StationEvent_t;

static QueueHandle_t s_station_events = nullptr;
static uint32_t s_ws_clients = 0;
static std::atomic<uint32_t> s_event_queue_drops(0);
static std::atomic<bool> s_ap_disrupted(false);
static std::atomic<bool> s_ap_routing(false);

#if SMARTCAR_STA_CONFIGURED
static std::atomic<bool> s_uplink_enabled(false);
static std::atomic<bool> s_control_armed(false);
static TaskHandle_t s_uplink_task = nullptr;

static void manageUplink(void*)
{
    uint32_t wait_ms = 5000U;
    uint32_t attempt_at = millis() - wait_ms;
    uint32_t napt_attempt_at = millis() - 5000U;
    bool napt_on = false;
    int channel = WiFi.channel();
    const uint32_t ap_ip = IPAddress(192, 168, 4, 1);
    const uint32_t ap_mask = IPAddress(255, 255, 255, 0);
    while (true) {
        const uint32_t now = millis();
        const bool enabled = s_uplink_enabled.load();
        const bool station_up = enabled && WiFi.status() == WL_CONNECTED;
        const uint32_t sta_ip = WiFi.localIP();
        const uint32_t sta_mask = WiFi.subnetMask();
        const bool overlap = station_up && sta_mask &&
            ((sta_ip ^ ap_ip) & (sta_mask & ap_mask)) == 0U;
        const bool route = station_up && sta_ip && sta_mask &&
            (uint32_t)WiFi.gatewayIP() != 0U && !overlap;
        if (napt_on != route && (!route || now - napt_attempt_at >= 5000U)) {
            napt_attempt_at = now;
            if (WiFi.AP.enableNAPT(route)) {
                napt_on = route;
            }
        }
        s_ap_routing.store(route && napt_on);
        const int new_channel = WiFi.channel();
        if (new_channel > 0 && new_channel != channel) {
            if (channel > 0) s_ap_disrupted.store(true);
            channel = new_channel;
        }
        if (overlap) {
            Serial.println("[WIFI] STA_SUBNET_CONFLICT; disconnecting upstream");
            WiFi.disconnect(false, false);
            attempt_at = now;
            wait_ms = 30000U;
        } else if (station_up) {
            wait_ms = 5000U;
            attempt_at = now;
        } else if (enabled && !s_control_armed.load() && now - attempt_at >= wait_ms) {
            // STA connect and the DHCP/NAPT operations stay off the CAN/WS loop.
            WiFi.begin(SMARTCAR_STA_SSID, SMARTCAR_STA_PASS);
            attempt_at = now;
            wait_ms = wait_ms < 15000U ? wait_ms * 2U : 30000U;
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}
#endif

static void WiFiManager_OnEvent(arduino_event_id_t event, arduino_event_info_t info)
{
    if (s_station_events == nullptr) return;
    StationEvent_t item = {};
    item.tick_ms = millis();
    if (event == ARDUINO_EVENT_WIFI_AP_STACONNECTED) {
        item.kind = WIFI_DIAG_STA_CONNECT;
        item.connected = 1U;
        memcpy(item.mac, info.wifi_ap_staconnected.mac, sizeof(item.mac));
        item.aid = info.wifi_ap_staconnected.aid;
    } else if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) {
        s_ap_disrupted.store(true);
        item.kind = WIFI_DIAG_STA_DISCONNECT;
        item.connected = 0U;
        memcpy(item.mac, info.wifi_ap_stadisconnected.mac, sizeof(item.mac));
        item.aid = info.wifi_ap_stadisconnected.aid;
        item.reason = info.wifi_ap_stadisconnected.reason;
    } else if (event == ARDUINO_EVENT_WIFI_AP_START) {
        item.kind = WIFI_DIAG_AP_START;
    } else if (event == ARDUINO_EVENT_WIFI_AP_STOP) {
        s_ap_disrupted.store(true);
        item.kind = WIFI_DIAG_AP_STOP;
    } else {
        return;
    }
    /* Wi-Fi event task only enqueues; Serial output stays in the main loop. */
    if (xQueueSend(s_station_events, &item, 0) != pdTRUE) {
        s_event_queue_drops.fetch_add(1, std::memory_order_relaxed);
    }
}

static WiFiStatus_t s_wifi_status = {
    .is_active = false,
    .ssid = {0},
    .ip_address = IPAddress(192, 168, 4, 1),
    .connected_clients = 0,
    .last_client_check_ms = 0
};

static char s_pass_storage[65] = {0};

bool WiFiManager_Init(const char* custom_ssid, const char* custom_pass)
{
    if (s_station_events == nullptr) s_station_events = xQueueCreate(4, sizeof(StationEvent_t));
    if (s_station_events != nullptr) xQueueReset(s_station_events);
    s_event_queue_drops.store(0, std::memory_order_relaxed);
    WiFi.onEvent(WiFiManager_OnEvent);
    const char* ssid = (custom_ssid != nullptr && strlen(custom_ssid) > 0) 
                       ? custom_ssid : WIFI_DEFAULT_AP_SSID;
    const char* pass = (custom_pass != nullptr && strlen(custom_pass) >= 8) 
                       ? custom_pass : SMART_CAR_AP_PASSWORD;

    strncpy(s_wifi_status.ssid, ssid, sizeof(s_wifi_status.ssid) - 1);
    s_wifi_status.ssid[sizeof(s_wifi_status.ssid) - 1] = '\0';

    strncpy(s_pass_storage, pass, sizeof(s_pass_storage) - 1);
    s_pass_storage[sizeof(s_pass_storage) - 1] = '\0';

    /* Bring up the AP first. Do not persist STA credentials in Wi-Fi NVS. */
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    s_wifi_status.is_active = false;
    s_wifi_status.connected_clients = 0;

    return true;
}

bool WiFiManager_Start(void)
{
    /* Configure custom IP: 192.168.4.1 */
    IPAddress local_ip(192, 168, 4, 1);
    IPAddress gateway(192, 168, 4, 1);
    IPAddress subnet(255, 255, 255, 0);

    if (!WiFi.softAPConfig(local_ip, gateway, subnet)) return false;

    bool ok = WiFi.softAP(
        s_wifi_status.ssid,
        s_pass_storage,
        WIFI_DEFAULT_AP_CHANNEL,
        0, /* broadcast SSID (not hidden) */
        WIFI_DEFAULT_MAX_CLIENTS
    );

    if (ok) {
        s_wifi_status.is_active = true;
        s_wifi_status.ip_address = WiFi.softAPIP();
        s_wifi_status.connected_clients = WiFi.softAPgetStationNum();
#if SMARTCAR_STA_CONFIGURED
        // In Arduino 3.x AP.config argument 4 is DHCP lease start, 5 is DNS.
        // Provision DNS before STA comes up so existing AP leases need no refresh.
        if (WiFi.AP.config(local_ip, gateway, subnet, IPAddress(192, 168, 4, 2), IPAddress(1, 1, 1, 1)) &&
            WiFi.mode(WIFI_AP_STA)) {
            WiFi.setAutoReconnect(false);
            s_uplink_enabled.store(true);
            if (!s_uplink_task && xTaskCreate(manageUplink, "wifi-uplink", 4096, nullptr, 1, &s_uplink_task) != pdPASS) {
                s_uplink_enabled.store(false);
                Serial.println("[WIFI] STA_TASK_FAILED");
            }
        } else {
            Serial.println("[WIFI] STA_SETUP_FAILED; local AP retained");
        }
#endif
    } else {
        s_wifi_status.is_active = false;
        Serial.println("[WIFI_ERROR] Failed to start SoftAP!");
    }

    return ok;
}

bool WiFiManager_Stop(void)
{
#if SMARTCAR_STA_CONFIGURED
    s_uplink_enabled.store(false);
    s_ap_routing.store(false);
#endif
    WiFi.softAPdisconnect(true);
    s_wifi_status.is_active = false;
    s_wifi_status.connected_clients = 0;
    return true;
}

bool WiFiManager_TakeApDisruption(void) { return s_ap_disrupted.exchange(false); }
bool WiFiManager_IsUplinkRouting(void) { return s_ap_routing.load(); }
void WiFiManager_SetControlArmed(bool armed)
{
#if SMARTCAR_STA_CONFIGURED
    s_control_armed.store(armed);
#else
    (void)armed;
#endif
}

void WiFiManager_Process(uint32_t current_time_ms)
{
    StationEvent_t item;
    uint8_t processed = 0U;
    while (s_station_events != nullptr && processed < 4U && xQueueReceive(s_station_events, &item, 0) == pdTRUE) {
        const uint8_t stations = WiFi.softAPgetStationNum();
        const uint32_t heap = ESP.getFreeHeap();
        const char* event_name = item.kind == WIFI_DIAG_STA_CONNECT ? "STA_CONNECT" :
            item.kind == WIFI_DIAG_STA_DISCONNECT ? "STA_DISCONNECT" :
            item.kind == WIFI_DIAG_AP_START ? "AP_EVENT_START" : "AP_EVENT_STOP";
        Serial.printf("[WIFI] %s t=%lu mac=%02X:%02X:%02X:%02X:%02X:%02X aid=%u reason=%u stations=%u ws=%lu heap=%lu\n",
            event_name, (unsigned long)item.tick_ms,
            item.mac[0], item.mac[1], item.mac[2], item.mac[3], item.mac[4], item.mac[5],
            item.aid, item.reason, stations, (unsigned long)s_ws_clients, (unsigned long)heap);
        ++processed;
    }
    static uint32_t reported_event_drops = 0;
    const uint32_t event_drops = s_event_queue_drops.load(std::memory_order_relaxed);
    if (event_drops != reported_event_drops) {
        reported_event_drops = event_drops;
        Serial.printf("[WIFI] event_queue_drops=%lu t=%lu stations=%u ws=%lu\n",
                      (unsigned long)event_drops, (unsigned long)current_time_ms,
                      (unsigned)WiFi.softAPgetStationNum(), (unsigned long)s_ws_clients);
    }
    if (!s_wifi_status.is_active) {
        return;
    }

    /* Update connected station count every 500 ms (non-blocking) */
    if ((current_time_ms - s_wifi_status.last_client_check_ms) >= 500U) {
        s_wifi_status.last_client_check_ms = current_time_ms;
        uint8_t count = WiFi.softAPgetStationNum();
        if (count != s_wifi_status.connected_clients) {
            Serial.printf("[WIFI] Station count changed: %u -> %u\n",
                          s_wifi_status.connected_clients, count);
            s_wifi_status.connected_clients = count;
        }
    }
}

uint32_t WiFiManager_GetEventQueueDropCount(void)
{
    return s_event_queue_drops.load(std::memory_order_relaxed);
}

void WiFiManager_SetWebSocketClientCount(uint32_t count)
{
    s_ws_clients = count;
}

bool WiFiManager_IsActive(void)
{
    return s_wifi_status.is_active;
}

uint8_t WiFiManager_GetClientCount(void)
{
    return s_wifi_status.connected_clients;
}

IPAddress WiFiManager_GetIP(void)
{
    return s_wifi_status.ip_address;
}

const WiFiStatus_t& WiFiManager_GetStatus(void)
{
    return s_wifi_status;
}
