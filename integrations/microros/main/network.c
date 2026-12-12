/**
 * \file            network.c
 * \brief           Wi-Fi station and micro-ROS worker lifetime.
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

/*
 * Lock order is network then mailbox. Only fixed-size copies enter the
 * mailbox under this lock. No SDK calls or I/O may wait in this section.
 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_generation;
static bool s_online, s_connect, s_closing;

static char s_agent[16];
static esp_netif_t* s_netif;
static bool s_initialized, s_attached, s_started, s_disconnect_handler,
    s_ip_handler;

/** \brief           Retire the generation and revoke before exposing loss. */
static void disconnect_locked(uint64_t now) {
    s_online = false;
    ++s_generation;
    fb_link_session(0);
    fb_link_status(&(fb_link_t){.state = FB_LINK_DISCONNECTED, .at_us = now});
}

/** \brief           Respond only to the two events registered by setup. */
static void network_event(void* ctx, esp_event_base_t base, int32_t id,
                          void* data) {
    (void)ctx;
    (void)data;
    uint64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    if (!s_closing) {
        if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
            s_online = true;
            s_connect = false;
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
    if (s_ip_handler &&
        esp_event_handler_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                     network_event) != ESP_OK)
        return false;
    s_ip_handler = false;
    if (s_disconnect_handler &&
        esp_event_handler_unregister(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                     network_event) != ESP_OK)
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

/** \brief           Read settings without erasing or persisting secrets. */
static bool setup(void) {
    wifi_config_t wifi = {0};
    nvs_handle_t nvs;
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
    /* The SDK default network stack and event loop have boot lifetime. */
    if (esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK)
        return false;
    esp_netif_config_t config = ESP_NETIF_DEFAULT_WIFI_STA();
    s_netif = esp_netif_new(&config);
    if (!s_netif || esp_netif_attach_wifi_station(s_netif) != ESP_OK)
        return false;
    s_attached = true;
    if (esp_wifi_set_default_wifi_sta_handlers() != ESP_OK)
        return false;
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = 0;
    if (esp_wifi_init(&cfg) != ESP_OK)
        return false;
    s_initialized = true;
    if (esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                   network_event, NULL) != ESP_OK)
        return false;
    s_disconnect_handler = true;
    if (esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, network_event,
                                   NULL) != ESP_OK)
        return false;
    s_ip_handler = true;
    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
        esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_STA, &wifi) != ESP_OK ||
        esp_wifi_start() != ESP_OK)
        return false;
    s_started = true;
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
    for (;;) {
        portENTER_CRITICAL(&s_lock);
        bool up = s_online, connect = s_connect;
        uint32_t generation = s_generation;
        s_connect = false;
        portEXIT_CRITICAL(&s_lock);
        if (!up) {
            fb_link_state_t state =
                generation ? FB_LINK_DISCONNECTED : FB_LINK_WAIT_NET;
            fb_link_t link = {.state = state, .at_us = esp_timer_get_time()};
            fb_network_status(generation, &link);
            if (connect && esp_wifi_connect() != ESP_OK) {
                portENTER_CRITICAL(&s_lock);
                if (!s_online)
                    s_connect = true;
                portEXIT_CRITICAL(&s_lock);
            }
        } else if (!fb_session_run(s_agent, generation))
            break;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    offline();
    vTaskDelete(NULL);
}

void fb_ros_start(void) {
    static bool s_entered;
    if (s_entered)
        return;
    s_entered = true;
    s_connect = true;
    if (!setup() || xTaskCreatePinnedToCore(worker, "uros", 16384, NULL, 5,
                                            NULL, 0) != pdPASS)
        offline();
}
