/**
 * \file            network.c
 * \brief           One Wi-Fi owner for ROS, Mobile and Hybrid modes.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "network.h"
#include "app.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "nvs.h"
#include "nvs_flash.h"
#ifdef FISHBOT_MOBILE
#include "esp_mobile.h"
#include "esp_random.h"
#include <stdio.h>
#include <string.h>
#endif

/*
 * Lock order is network then mailbox. Only fixed-size copies enter the
 * mailbox under this lock. No SDK calls or I/O may wait in this section.
 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_generation;
static bool s_online, s_connect, s_closing;
static esp_netif_t* s_netif;
static int32_t s_down = WIFI_EVENT_STA_DISCONNECTED;

#ifdef FISHBOT_ROS
static char s_agent[16];
#endif
#ifdef FISHBOT_MOBILE
static const fb_esp_settings_t* s_settings;
static fb_web_info_t s_panel;
static bool s_lost_handler;

bool fb_mobile_manual(void) {
    portENTER_CRITICAL(&s_lock);
    bool manual = s_panel.available && s_panel.ap && !s_panel.secure &&
                  s_settings && s_settings->local_manual && s_panel.pin;
    portEXIT_CRITICAL(&s_lock);
    return manual;
}

/** \brief           Called only after starting Wi-Fi, outside all locks. */
static uint32_t new_pin(void) {
    return 10000000u + esp_random() % 90000000u;
}

bool fb_esp_pair_once(const char* input) {
    static int64_t s_retry;
    int64_t now = esp_timer_get_time();
    if (!input || now < s_retry || !fb_mobile_manual())
        return false;
    s_retry = now + 1000000;
    uint32_t value = 0;
    if (strlen(input) != 8)
        return false;
    for (unsigned i = 0; i < 8; ++i) {
        if (input[i] < '0' || input[i] > '9')
            return false;
        value = value * 10u + (unsigned)(input[i] - '0');
    }
    uint32_t next = new_pin();
    portENTER_CRITICAL(&s_lock);
    bool match = s_online && value && value == s_panel.pin && value != next;
    if (match)
        s_panel.pin = next;
    portEXIT_CRITICAL(&s_lock);
    return match;
}

void fb_mobile_panel(fb_panel_input_t* out) {
    portENTER_CRITICAL(&s_lock);
    out->web = s_panel;
    portEXIT_CRITICAL(&s_lock);
}

bool fb_esp_peer(uint32_t address) {
    esp_netif_ip_info_t info;
    return s_netif && esp_netif_get_ip_info(s_netif, &info) == ESP_OK &&
           info.ip.addr && info.netmask.addr &&
           !((address ^ info.ip.addr) & info.netmask.addr);
}

bool fb_esp_online(uint32_t* generation) {
    portENTER_CRITICAL(&s_lock);
    *generation = s_generation;
    bool online = s_online;
    portEXIT_CRITICAL(&s_lock);
    return online;
}

bool fb_esp_submit(uint32_t generation, const fb_mailbox_t* message) {
    /* Same network -> mailbox lock order as disconnect_locked. */
    portENTER_CRITICAL(&s_lock);
    bool ok = s_online && generation == s_generation && message &&
              fb_mobile_submit(message);
    portEXIT_CRITICAL(&s_lock);
    return ok;
}
#endif
static bool s_initialized, s_attached, s_started, s_disconnect_handler,
    s_ip_handler;

/** \brief           Retire the generation and revoke before exposing loss. */
static void disconnect_locked(uint64_t now) {
#ifdef FISHBOT_MOBILE
    if (s_online)
        fb_mobile_submit(&(fb_mailbox_t){.revoke = true});
    s_panel.address[0] = 0;
#endif
    s_online = false;
    ++s_generation;
    fb_link_session(0);
#ifdef FISHBOT_ROS
    fb_link_status(&(fb_link_t){.state = FB_LINK_DISCONNECTED, .at_us = now});
#else
    (void)now;
#endif
}

/** \brief           Invalidate previous clients before a new IP is used. */
static void network_event(void* ctx, esp_event_base_t base, int32_t id,
                          void* data) {
    (void)ctx;
    (void)data;
    uint64_t now = esp_timer_get_time();
#ifdef FISHBOT_MOBILE
    char address[16] = {0};
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t* ip = data;
        snprintf(address, sizeof address, IPSTR, IP2STR(&ip->ip_info.ip));
    }
#endif
    portENTER_CRITICAL(&s_lock);
    if (!s_closing) {
        if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
#ifdef FISHBOT_MOBILE
            if (s_online)
                disconnect_locked(now);
            memcpy(s_panel.address, address, sizeof address);
#endif
            s_online = true;
            s_connect = false;
#ifdef FISHBOT_MOBILE
        } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
            ++s_generation;
            fb_mobile_submit(&(fb_mailbox_t){.revoke = true});
        } else if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
            disconnect_locked(now);
            s_connect = true;
#endif
        } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
            disconnect_locked(now);
            s_connect = true;
        }
    }
    portEXIT_CRITICAL(&s_lock);
}

bool fb_network_online(uint32_t generation) {
    portENTER_CRITICAL(&s_lock);
    bool ok = s_online && generation == s_generation;
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

bool fb_network_admit(uint32_t generation, uint64_t session) {
    portENTER_CRITICAL(&s_lock);
    bool ok = session && s_online && generation == s_generation;
    if (ok)
        fb_link_session(session);
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

void fb_network_status(uint32_t generation, const fb_link_t* link) {
    portENTER_CRITICAL(&s_lock);
    if (generation == s_generation && s_online == link->network)
        fb_link_status(link);
    portEXIT_CRITICAL(&s_lock);
}

/** \brief           Release in reverse order, retaining any failed owner. */
static bool close_network(void) {
    if (s_started && esp_wifi_stop() != ESP_OK)
        return false;
    s_started = false;
#ifdef FISHBOT_MOBILE
    if (s_lost_handler &&
        esp_event_handler_unregister(IP_EVENT, IP_EVENT_STA_LOST_IP,
                                     network_event) != ESP_OK)
        return false;
    s_lost_handler = false;
#endif
    if (s_ip_handler &&
        esp_event_handler_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                     network_event) != ESP_OK)
        return false;
    s_ip_handler = false;
    if (s_disconnect_handler &&
        esp_event_handler_unregister(WIFI_EVENT, s_down, network_event) !=
            ESP_OK)
        return false;
    s_disconnect_handler = false;
    if (s_initialized && esp_wifi_deinit() != ESP_OK)
        return false;
    s_initialized = false;
    if (s_attached &&
        esp_wifi_clear_default_wifi_driver_and_handlers(s_netif) != ESP_OK)
        return false;
    s_attached = false;
    if (s_netif)
        esp_netif_destroy(s_netif);
    s_netif = NULL;
    return true;
}

/** \brief           Provision at boot without erasing an invalid NVS. */
static bool setup(void) {
    wifi_config_t wifi = {0};
    nvs_handle_t nvs;
#ifdef FISHBOT_MOBILE
    if (nvs_flash_init() != ESP_OK ||
        nvs_open("fishbot", NVS_READWRITE, &nvs) != ESP_OK)
        return false;
    s_settings = fb_esp_settings(nvs, &wifi);
#ifdef FISHBOT_ROS
    size_t len = sizeof s_agent;
    struct in_addr ip;
    if (nvs_get_str(nvs, "agent", s_agent, &len) != ESP_OK ||
        !inet_aton(s_agent, &ip))
        s_agent[0] = 0;
#endif
    nvs_close(nvs);
    if (!s_settings)
        return false;
    bool ap = s_settings->ap;
    s_connect = !ap;
#else
    if (nvs_flash_init() != ESP_OK ||
        nvs_open("fishbot", NVS_READONLY, &nvs) != ESP_OK)
        return false;
    size_t sa = sizeof s_agent, ss = sizeof wifi.sta.ssid,
           sp = sizeof wifi.sta.password;
    bool have =
        nvs_get_str(nvs, "agent", s_agent, &sa) == ESP_OK &&
        nvs_get_str(nvs, "ssid", (char*)wifi.sta.ssid, &ss) == ESP_OK &&
        nvs_get_str(nvs, "wifi_key", (char*)wifi.sta.password, &sp) == ESP_OK;
    nvs_close(nvs);
    struct in_addr ip;
    if (!have || ss <= 1 || sp < 9 || !inet_aton(s_agent, &ip))
        return false;
#endif
    /* The SDK default network stack and event loop have boot lifetime. */
    if (esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK)
        return false;
    unsigned mode = WIFI_MODE_STA, iface = WIFI_IF_STA;
#ifdef FISHBOT_MOBILE
    if (ap) {
        esp_netif_config_t config = ESP_NETIF_DEFAULT_WIFI_AP();
        mode = WIFI_MODE_AP;
        iface = WIFI_IF_AP;
        s_down = WIFI_EVENT_AP_STADISCONNECTED;
        s_netif = esp_netif_new(&config);
        if (!s_netif || esp_netif_attach_wifi_ap(s_netif) != ESP_OK)
            return false;
        s_attached = true;
        if (esp_wifi_set_default_wifi_ap_handlers() != ESP_OK)
            return false;
    } else
#endif
    {
        esp_netif_config_t config = ESP_NETIF_DEFAULT_WIFI_STA();
        s_netif = esp_netif_new(&config);
        if (!s_netif || esp_netif_attach_wifi_station(s_netif) != ESP_OK)
            return false;
        s_attached = true;
        if (esp_wifi_set_default_wifi_sta_handlers() != ESP_OK)
            return false;
    }
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = 0;
    if (esp_wifi_init(&cfg) != ESP_OK)
        return false;
    s_initialized = true;
    if (esp_event_handler_register(WIFI_EVENT, s_down, network_event, NULL) !=
        ESP_OK)
        return false;
    s_disconnect_handler = true;
    if (mode == WIFI_MODE_STA) {
        if (esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                       network_event, NULL) != ESP_OK)
            return false;
        s_ip_handler = true;
#ifdef FISHBOT_MOBILE
        if (esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP,
                                       network_event, NULL) != ESP_OK)
            return false;
        s_lost_handler = true;
#endif
    }
    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
        esp_wifi_set_mode(mode) != ESP_OK ||
        esp_wifi_set_config(iface, &wifi) != ESP_OK ||
        esp_wifi_start() != ESP_OK)
        return false;
    s_started = true;
#ifdef FISHBOT_MOBILE
    esp_netif_ip_info_t info;
    char address[16] = {0};
    if (ap) {
        if (esp_netif_get_ip_info(s_netif, &info) != ESP_OK || !info.ip.addr)
            return false;
        snprintf(address, sizeof address, IPSTR, IP2STR(&info.ip));
    }
    portENTER_CRITICAL(&s_lock);
    memcpy(s_panel.name, s_settings->device, sizeof s_panel.name);
    s_panel.ap = ap;
    s_panel.secure = s_settings->secure;
    if (ap) {
        memcpy(s_panel.address, address, sizeof address);
        s_online = true;
    }
    portEXIT_CRITICAL(&s_lock);
#endif
    return true;
}

/** \brief           Make late events harmless before releasing any handle. */
static void offline(void) {
    uint64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    s_closing = true;
    s_connect = false;
    disconnect_locked(now);
    portEXIT_CRITICAL(&s_lock);
    bool released = close_network();
    ESP_LOGW("network", "offline, cleanup=%d", released);
}

/** \brief           Serialize retries, construction and finalization. */
static void worker(void* arg) {
    (void)arg;
#ifdef FISHBOT_MOBILE
    unsigned retries = 0;
#endif
    for (;;) {
        portENTER_CRITICAL(&s_lock);
        bool up = s_online, connect = s_connect;
        uint32_t generation = s_generation;
        s_connect = false;
        portEXIT_CRITICAL(&s_lock);
        if (!up) {
#ifdef FISHBOT_ROS
            fb_link_state_t state =
                generation ? FB_LINK_DISCONNECTED : FB_LINK_WAIT_NET;
            fb_link_t link = {.state = state, .at_us = esp_timer_get_time()};
            fb_network_status(generation, &link);
#else
            (void)generation;
#endif
#ifdef FISHBOT_MOBILE
            if (++retries >= 30) {
                fb_esp_recover();
                break;
            }
#endif
            if (connect && esp_wifi_connect() != ESP_OK) {
                portENTER_CRITICAL(&s_lock);
                if (!s_online)
                    s_connect = true;
                portEXIT_CRITICAL(&s_lock);
            }
        }
#ifdef FISHBOT_MOBILE
        else {
            retries = 0;
#ifdef FISHBOT_ROS
            if (!s_settings->ap && s_agent[0] &&
                !fb_session_run(s_agent, generation))
                s_agent[0] = 0;
            if (!s_agent[0] || s_settings->ap)
                fb_network_status(generation,
                                  &(fb_link_t){.state = FB_LINK_LOCAL,
                                               .network = true,
                                               .at_us = esp_timer_get_time()});
#endif
        }
#else
        else if (!fb_session_run(s_agent, generation))
            break;
#endif
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#ifndef FISHBOT_MOBILE
    offline();
#endif
    vTaskDelete(NULL);
}

#ifdef FISHBOT_MOBILE
void fb_mobile_start(void) {
#else
void fb_ros_start(void) {
#endif
    static bool s_entered;
    if (s_entered)
        return;
    s_entered = true;
    s_connect = true;
#ifdef FISHBOT_ROS
    const char* task = "uros";
    const unsigned stack = 16384;
#else
    const char* task = "network";
    const unsigned stack = 4096;
#endif
    if (!setup() || xTaskCreatePinnedToCore(worker, task, stack, NULL, 5, NULL,
                                            0) != pdPASS) {
        offline();
        return;
    }
#ifdef FISHBOT_MOBILE
    bool serving = fb_esp_serve(s_settings);
    uint32_t pin = serving && s_settings->local_manual ? new_pin() : 0;
    portENTER_CRITICAL(&s_lock);
    s_panel.pin = pin;
    s_panel.available = serving;
    portEXIT_CRITICAL(&s_lock);
    if (!serving)
        ESP_LOGE("network", "Web unavailable, check device provisioning");
#endif
}
