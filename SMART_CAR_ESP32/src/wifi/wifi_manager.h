/**
  ******************************************************************************
  * @file    wifi_manager.h
  * @brief   Wi-Fi SoftAP and Network Management for ESP32 Gateway (Task 07)
  *          Smart Car System - Project DOAN2
  ******************************************************************************
  * @attention
  *
  * Operational Rules:
  * 1. Broadcasts standalone Wi-Fi SoftAP (SSID: "SMART_CAR_AP", IP: 192.168.4.1).
  * 2. No external router or internet connection required.
  * 3. Non-blocking initialization - never stalls the CAN Gateway processing loop.
  * 4. Passwords are never logged in cleartext.
  * 5. Reconnection or station disconnects never reset CAN Gateway.
  *
  ******************************************************************************
  */

#pragma once

#include <Arduino.h>
#include <WiFi.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WIFI_DEFAULT_AP_SSID      "SMART_CAR_AP"
#define WIFI_DEFAULT_AP_CHANNEL   1
#define WIFI_DEFAULT_MAX_CLIENTS  4

typedef struct {
    bool        is_active;
    char        ssid[33];
    IPAddress   ip_address;
    uint8_t     connected_clients;
    uint32_t    last_client_check_ms;
} WiFiStatus_t;

/**
  * @brief  Initialize Wi-Fi peripheral in SoftAP mode.
  * @param  custom_ssid Optional custom SSID (pass nullptr for default).
  * @param  custom_pass Optional custom password (pass nullptr for default).
  * @retval true on success, false on failure.
  */
bool WiFiManager_Init(const char* custom_ssid, const char* custom_pass);

/**
  * @brief  Start broadcasting the SoftAP.
  * @retval true on success, false on failure.
  */
bool WiFiManager_Start(void);

/**
  * @brief  Stop SoftAP.
  * @retval true on success.
  */
bool WiFiManager_Stop(void);

/**
  * @brief  Periodic background monitoring loop (tracks station count, non-blocking).
  * @param  current_time_ms System timestamp in ms.
  */
void WiFiManager_Process(uint32_t current_time_ms);
bool WiFiManager_TakeApDisruption(void);
bool WiFiManager_IsUplinkRouting(void);
void WiFiManager_SetControlArmed(bool armed);

/** Update the WebSocket client snapshot used by station lifecycle diagnostics. */
void WiFiManager_SetWebSocketClientCount(uint32_t count);

/**
  * @brief  Query if SoftAP is currently active.
  * @retval true if active.
  */
bool WiFiManager_IsActive(void);

/**
  * @brief  Get number of connected Wi-Fi stations.
  * @retval Station count (0..4).
  */
uint8_t WiFiManager_GetClientCount(void);
uint32_t WiFiManager_GetEventQueueDropCount(void);

/**
  * @brief  Get local IP address of the SoftAP interface.
  * @retval IPAddress (usually 192.168.4.1).
  */
IPAddress WiFiManager_GetIP(void);

/**
  * @brief  Retrieve snapshot of Wi-Fi status.
  * @retval const reference to WiFiStatus_t.
  */
const WiFiStatus_t& WiFiManager_GetStatus(void);

#ifdef __cplusplus
}
#endif
