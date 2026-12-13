/**
 * \file            esp_settings.c
 * \brief           Persist one validated Wi-Fi transaction before CPU1 starts.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "app.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_mobile.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t version;
    uint8_t ap;
    char ssid[32], password[64];
    uint8_t reserved[3];
    uint32_t crc;
} profile_t;

static RTC_NOINIT_ATTR profile_t s_pending;
static RTC_NOINIT_ATTR uint32_t s_fallback;
static fb_esp_settings_t s_config;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_rebooting;

#define FB_AP_RECOVERY UINT32_C(0x46524150)

/** \brief           Cover the complete configuration preceding the checksum. */
static uint32_t checksum(const profile_t* p) {
    return esp_rom_crc32_le(0, (const uint8_t*)p, offsetof(profile_t, crc));
}

/** \brief           Validate retained memory, including terminators. */
static bool valid(const profile_t* p) {
    return p->version && p->ap <= 1 && p->crc == checksum(p) &&
           memchr(p->ssid, 0, sizeof p->ssid) && (p->ap || p->ssid[0]) &&
           memchr(p->password, 0, sizeof p->password) &&
           strlen(p->password) >= 8;
}

/** \brief           Best effort erase of unused credential copies. */
static void wipe(void* address, size_t size) {
    volatile char* p = address;
    while (size--)
        *p++ = 0;
}

/** \brief           Only accept a retained update after a software reset. */
static bool restore(nvs_handle_t nvs, profile_t* current) {
    size_t n = sizeof *current;
    esp_err_t err = nvs_get_blob(nvs, "mobile_cfg", current, &n);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        n = sizeof current->ssid;
        err = nvs_get_str(nvs, "ssid", current->ssid, &n);
        if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
            return false;
        current->ap = !current->ssid[0];
        n = sizeof current->password;
        if (nvs_get_str(nvs, current->ap ? "ap_key" : "wifi_key",
                        current->password, &n) != ESP_OK)
            return false;
        current->version = 1;
        current->crc = checksum(current);
    } else if (err != ESP_OK || n != sizeof *current)
        return false;
    if (!valid(current))
        return false;
    if (esp_reset_reason() == ESP_RST_SW && valid(&s_pending) &&
        s_pending.version == current->version + 1u) {
        if (nvs_set_blob(nvs, "mobile_cfg", &s_pending, sizeof s_pending) !=
                ESP_OK ||
            nvs_commit(nvs) != ESP_OK)
            return false;
        *current = s_pending;
    }
    return true;
}

/** \brief           Halt the uncommissioned device for boot-time commit. */
static void reboot(void* arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

const fb_esp_settings_t* fb_esp_settings(nvs_handle_t nvs,
                                         wifi_config_t* wifi) {
    profile_t active = {0};
    bool ok = restore(nvs, &active);
    wipe(&s_pending, sizeof s_pending);
    bool fallback =
        esp_reset_reason() == ESP_RST_SW && s_fallback == FB_AP_RECOVERY;
    s_fallback = 0;
    uint8_t mac[6];
    if (!ok || esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        wipe(&active, sizeof active);
        return NULL;
    }
    snprintf(s_config.device, sizeof s_config.device,
             "FISHBOT-%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3],
             mac[4], mac[5]);
    char ap_key[64] = {0};
    size_t n = sizeof ap_key;
    s_config.recovery =
        nvs_get_str(nvs, "ap_key", ap_key, &n) == ESP_OK && n >= 9;
    s_config.version = active.version;
    s_config.ap = active.ap || (fallback && s_config.recovery);
    if (s_config.ap) {
        wifi->ap.max_connection = 2;
        wifi->ap.authmode = WIFI_AUTH_WPA2_PSK;
        wifi->ap.channel = 6;
        wifi->ap.ssid_len = strlen(s_config.device);
        memcpy(wifi->ap.ssid, s_config.device, wifi->ap.ssid_len);
        memcpy(wifi->ap.password, active.ap ? active.password : ap_key,
               sizeof wifi->ap.password);
    } else {
        memcpy(wifi->sta.ssid, active.ssid, sizeof wifi->sta.ssid);
        memcpy(wifi->sta.password, active.password, sizeof wifi->sta.password);
        wifi->sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    }
    wipe(&active, sizeof active);
    wipe(ap_key, sizeof ap_key);

    /* Explicit dev mode is restricted to AP and has no pairing capability. */
    uint8_t dev = 0;
    esp_err_t dev_result = nvs_get_u8(nvs, "dev_http", &dev);
    uint64_t bound = 0;
    esp_err_t grant = nvs_get_u64(nvs, "manual_ap", &bound);
    s_config.local_manual = false;
    if (grant != ESP_ERR_NVS_NOT_FOUND) {
#ifdef FISHBOT_ROS
        return NULL;
#else
        /* Separate USB-only provisioning. A dev AP, a recovery AP and a
         * profile restored on another board do not inherit this grant. */
        uint64_t expected = 0x4d01u;
        for (unsigned i = 0; i < sizeof mac; ++i)
            expected = (expected << 8) | mac[i];
        if (grant != ESP_OK || dev_result != ESP_ERR_NVS_NOT_FOUND ||
            !s_config.ap || fallback || !s_config.recovery ||
            s_config.version != 1 || bound != expected)
            return NULL;
        s_config.local_manual = true;
#endif
    }
    s_config.secure = !s_config.local_manual &&
                      (!s_config.ap || dev_result != ESP_OK || dev != 1);
    n = sizeof s_config.pairing;
    if (s_config.secure &&
        nvs_get_str(nvs, "pair_key", s_config.pairing, &n) == ESP_OK &&
        n >= 17) {
        for (size_t i = 0; i < n - 1; ++i) {
            char c = s_config.pairing[i];
            if (c < 33 || c > 126 || c == '"' || c == '\\') {
                wipe(s_config.pairing, sizeof s_config.pairing);
                break;
            }
        }
    } else {
        wipe(s_config.pairing, sizeof s_config.pairing);
    }
    return &s_config;
}

/** \brief           Never retain two transactions or change while active. */
static bool reserve(void) {
    fb_control_snapshot_t c;
    fb_readings_t sensors;
    if (!fb_snapshot(&c, &sensors) || c.commissioned || !c.disabled ||
        c.arm_epoch || c.state != FB_IDLE || !c.stationary)
        return false;
    portENTER_CRITICAL(&s_lock);
    bool ok = !s_rebooting;
    s_rebooting = true;
    portEXIT_CRITICAL(&s_lock);
    if (ok && !fb_mobile_submit(&(fb_mailbox_t){.revoke = true})) {
        portENTER_CRITICAL(&s_lock);
        s_rebooting = false;
        portEXIT_CRITICAL(&s_lock);
        return false;
    }
    return ok;
}

/** \brief           Delay reset to allow the pending ACK to leave CPU0. */
static bool schedule(void) {
    if (xTaskCreatePinnedToCore(reboot, "fb-config", 3072, NULL, 4, NULL, 0) ==
        pdPASS)
        return true;
    wipe(&s_pending, sizeof s_pending);
    s_fallback = 0;
    portENTER_CRITICAL(&s_lock);
    s_rebooting = false;
    portEXIT_CRITICAL(&s_lock);
    return false;
}

bool fb_esp_change(bool ap, const char* ssid, const char* password,
                   uint32_t version) {
    if (!s_config.secure || !s_config.pairing[0] || !version ||
        version != s_config.version + 1u ||
        (!ap && (!ssid[0] || strlen(ssid) >= sizeof s_pending.ssid)) ||
        strlen(password) < 8 || strlen(password) >= sizeof s_pending.password ||
        !reserve())
        return false;
    s_pending.ap = ap;
    s_pending.version = version;
    if (!ap)
        memcpy(s_pending.ssid, ssid, strlen(ssid) + 1);
    memcpy(s_pending.password, password, strlen(password) + 1);
    s_pending.crc = checksum(&s_pending);
    return schedule();
}

void fb_esp_recover(void) {
    if (s_config.recovery && reserve()) {
        s_fallback = FB_AP_RECOVERY;
        if (!schedule())
            ESP_LOGW("network", "AP recovery reset unavailable");
    }
}
