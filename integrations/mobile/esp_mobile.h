/**
 * \file            esp_mobile.h
 * \brief           Boot settings and HTTP ownership within the Wi-Fi adapter.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_ESP_MOBILE_H
#define FISHBOT_ESP_MOBILE_H

#include "esp_wifi.h"
#include "nvs.h"
#include <stdbool.h>

typedef struct {
    char device[21], pairing[65];
    bool ap, secure, recovery;
    uint32_t version;
} fb_esp_settings_t;

/**
 * \brief           Read provisioning and apply a retained transaction.
 * \param[in]       nvs: Borrowed namespace, writable during startup only.
 * \param[out]      wifi: Exclusive zeroed SDK settings.
 * \return          Immutable boot settings or null to remain offline.
 */
const fb_esp_settings_t* fb_esp_settings(nvs_handle_t nvs, wifi_config_t* wifi);

/**
 * \brief           Stage a new Wi-Fi profile from authenticated HTTP context.
 * \param[in]       ap: True for the device-specific access point.
 * \param[in]       ssid: Borrowed station identifier, ignored for AP.
 * \param[in]       password: Borrowed Wi-Fi credential.
 * \param[in]       version: Next configuration revision.
 * \return          True if scheduled for installation during the next boot.
 */
bool fb_esp_change(bool ap, const char* ssid, const char* password,
                   uint32_t version);

/**
 * \brief           Reboot into the provisioned AP after bounded STA retries.
 * \note            Called only by the network owner. No Flash writes here.
 */
void fb_esp_recover(void);

/**
 * \brief           Check the current wireless generation from HTTP context.
 * \param[out]      generation: Receives a copy, never shared.
 * \return          True while this network accepts browser connections.
 */
bool fb_esp_online(uint32_t* generation);

/**
 * \brief           Restrict the service to peers in the interface subnet.
 * \param[in]       address: IPv4 in network order.
 * \return          False while disconnected or outside the local subnet.
 */
bool fb_esp_peer(uint32_t address);

/**
 * \brief           Install one HTTPS service from boot-time settings.
 * \param[in]       cfg: Boot lifetime settings with no radio credentials.
 * \return          True when HTTP handlers and the telemetry pump are live.
 */
bool fb_esp_serve(const fb_esp_settings_t* cfg);

#endif
