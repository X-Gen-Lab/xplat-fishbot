/**
 * \file            esp_server.c
 * \brief           Serialized device WebSocket owner with bounded telemetry.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "esp_heap_caps.h"
#include "esp_https_server.h"
#include "esp_log.h"
#include "esp_mobile.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mdns.h"
#include "mobile.h"
#include "profile.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

enum { FB_WEB_LIMIT = 2, FB_PEM_LIMIT = 4000 };
typedef struct {
    int fd;
    uint32_t generation;
    bool active, closing;
} client_t;

static client_t s_clients[FB_WEB_LIMIT];
static httpd_handle_t s_server;
static fb_mobile_options_t s_options;
static uint8_t s_input[FB_INPUT];
static char s_output[FB_OUTPUT];
static bool s_queued;
static const client_t* s_request;
static portMUX_TYPE s_pulse = portMUX_INITIALIZER_UNLOCKED;

/** \brief           Require the actual device address or its mDNS name. */
static bool local(httpd_req_t* req, bool websocket) {
    struct sockaddr_in peer = {0};
    socklen_t length = sizeof peer;
    int fd = httpd_req_to_sockfd(req);
    if (getpeername(fd, (struct sockaddr*)&peer, &length) ||
        peer.sin_family != AF_INET || !fb_esp_peer(peer.sin_addr.s_addr))
        return false;
    char host[40], name[40], origin[56], expected[56];
    fb_panel_input_t state = {0};
    fb_mobile_panel(&state);
    snprintf(name, sizeof name, "%s.local", state.web.name);
    if (!state.web.available || !state.web.address[0] ||
        httpd_req_get_hdr_value_str(req, "Host", host, sizeof host) != ESP_OK ||
        (strcasecmp(host, name) && strcmp(host, state.web.address)))
        return false;
    if (!websocket)
        return true;
    snprintf(expected, sizeof expected, "%s://%s",
             state.web.secure ? "https" : "http", host);
    return httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof origin) ==
               ESP_OK &&
           !strcasecmp(origin, expected);
}

/** \brief           Serve exactly the gzip stream bound into the image. */
static esp_err_t home(httpd_req_t* req) {
    extern const uint8_t start[] __asm__("_binary_console_gz_start");
    extern const uint8_t end[] __asm__("_binary_console_gz_end");
    if (!local(req, false) ||
        httpd_resp_set_type(req, "text/html; charset=utf-8") != ESP_OK ||
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip") != ESP_OK ||
        httpd_resp_set_hdr(req, "Connection", "close") != ESP_OK ||
        httpd_resp_set_hdr(req, "Cache-Control", "no-store") != ESP_OK ||
        httpd_resp_set_hdr(req, "X-Frame-Options", "DENY") != ESP_OK ||
        httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff") != ESP_OK)
        return ESP_FAIL;
    if (httpd_resp_send(req, (const char*)start, end - start) != ESP_OK)
        return ESP_FAIL;
    return httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
}

/** \brief           Reject cross-site upgrades before any service data. */
static esp_err_t origin(httpd_req_t* req) {
    return local(req, true) ? ESP_OK : ESP_FAIL;
}

/** \brief           Called by HTTPD during cleanup, before descriptor reuse. */
static void release(void* context) {
    client_t* client = context;
    fb_mobile_close((unsigned)(client - s_clients));
    *client = (client_t){0};
}

/** \brief           Assign an exclusive slot only after a successful upgrade.
 */
static esp_err_t attach(httpd_req_t* req) {
    uint32_t generation;
    int fd = httpd_req_to_sockfd(req);
    const int immediate = 1;
    const struct timeval send_limit = {.tv_usec = 80000};
    const struct timeval receive_limit = {.tv_usec = 250000};
    if (!fb_esp_online(&generation) ||
        httpd_ws_get_fd_info(req->handle, fd) != HTTPD_WS_CLIENT_WEBSOCKET ||
        /* HTTPD sends the frame header and its payload separately. Keep
         * short mobile replies independent of a delayed header ACK. */
        (s_options.pair_once && setsockopt(fd, IPPROTO_TCP, TCP_NODELAY,
                                           &immediate, sizeof immediate)) ||
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &send_limit,
                   sizeof send_limit) ||
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &receive_limit,
                   sizeof receive_limit))
        return ESP_FAIL;
    for (unsigned i = 0; i < FB_WEB_LIMIT; ++i) {
        if (!s_clients[i].active) {
            s_clients[i] =
                (client_t){.fd = fd, .generation = generation, .active = true};
            req->sess_ctx = &s_clients[i];
            req->free_ctx = release;
            return ESP_OK;
        }
    }
    return ESP_FAIL;
}

/** \brief           Each frame belongs to exactly one Wi-Fi epoch. */
static bool current(const client_t* client) {
    uint32_t generation;
    return !client->closing && fb_esp_online(&generation) &&
           client->generation == generation;
}

/** \brief           Check the epoch again at the actual mailbox commit. */
static bool radio_submit(const fb_mailbox_t* m) {
    return s_request && !s_request->closing &&
           fb_esp_submit(s_request->generation, m);
}

/** \brief           Check the same generation at configuration admission. */
static bool configure(bool ap, const char* ssid, const char* password,
                      uint32_t version) {
    return s_request && current(s_request) &&
           fb_esp_change(ap, ssid, password, version);
}

/** \brief           SDK invokes handlers, disconnects and polls on one task. */
static esp_err_t command(httpd_req_t* req) {
    client_t* client = req->sess_ctx;
    if (!client)
        return ESP_FAIL;
    httpd_ws_frame_t frame = {.payload = s_input};
    if (!current(client) ||
        httpd_ws_recv_frame(req, &frame, sizeof s_input) != ESP_OK ||
        !current(client) || !frame.final || frame.type != HTTPD_WS_TYPE_TEXT ||
        !frame.len || frame.len > FB_INPUT) {
        memset(s_input, 0, sizeof s_input);
        return ESP_FAIL;
    }
    unsigned slot = (unsigned)(client - s_clients);
    s_request = client;
    size_t n = fb_mobile_frame(slot, (const char*)s_input, frame.len,
                               esp_timer_get_time(), s_output);
    s_request = NULL;
    memset(s_input, 0, sizeof s_input);
    if (!n || !current(client))
        return ESP_FAIL;
    httpd_ws_frame_t reply = {
        .type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t*)s_output, .len = n};
    return httpd_ws_send_frame(req, &reply);
}

/** \brief           Allow at most one pending telemetry callback. */
static void complete(void) {
    portENTER_CRITICAL(&s_pulse);
    s_queued = false;
    portEXIT_CRITICAL(&s_pulse);
}

/** \brief           Snapshot only when dequeued, drop a blocked connection. */
static void publish(void* arg) {
    (void)arg;
    static uint64_t s_last;
    uint64_t now = esp_timer_get_time();
    if (!s_last || now - s_last >= 1000000) {
        s_last = now;
        s_options.heap = heap_caps_get_free_size(MALLOC_CAP_8BIT);
        s_options.largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
        s_options.stack = uxTaskGetStackHighWaterMark(NULL);
    }
    for (unsigned i = 0; i < FB_WEB_LIMIT; ++i) {
        client_t* c = &s_clients[i];
        if (!c->active || c->closing)
            continue;
        if (current(c)) {
            size_t n = fb_mobile_poll(i, esp_timer_get_time(), s_output);
            httpd_ws_frame_t frame = {.type = HTTPD_WS_TYPE_TEXT,
                                      .payload = (uint8_t*)s_output,
                                      .len = n};
            if (!n || (current(c) && httpd_ws_send_frame_async(
                                         s_server, c->fd, &frame) == ESP_OK))
                continue;
        }
        c->closing = true;
        fb_mobile_close(i);
        shutdown(c->fd, SHUT_RDWR);
    }
    complete();
}

/** \brief           CPU0 task, separate from all control timers. */
static void pulse(void* arg) {
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));
        portENTER_CRITICAL(&s_pulse);
        bool ready = !s_queued;
        s_queued = true;
        portEXIT_CRITICAL(&s_pulse);
        if (ready && httpd_queue_work(s_server, publish, NULL) != ESP_OK)
            complete();
    }
}

/** \brief           TLS credentials belong to the device, never the build. */
static bool start_server(bool secure) {
    httpd_ssl_config_t cfg = HTTPD_SSL_CONFIG_DEFAULT();
    cfg.httpd.core_id = 0;
    cfg.httpd.stack_size = 12288;
    cfg.httpd.max_open_sockets = FB_WEB_LIMIT;
    cfg.httpd.lru_purge_enable = false;
    cfg.httpd.recv_wait_timeout = 2;
    cfg.httpd.send_wait_timeout = 2;
    cfg.tls_handshake_timeout_ms = 3000;
    if (!secure) {
        cfg.transport_mode = HTTPD_SSL_TRANSPORT_INSECURE;
        return httpd_ssl_start(&s_server, &cfg) == ESP_OK;
    }
    nvs_handle_t nvs;
    if (nvs_open("fishbot", NVS_READONLY, &nvs) != ESP_OK)
        return false;
    char* cert = malloc(FB_PEM_LIMIT);
    char* key = malloc(FB_PEM_LIMIT);
    cfg.servercert = (const uint8_t*)cert;
    cfg.prvtkey_pem = (const uint8_t*)key;
    cfg.servercert_len = cfg.prvtkey_len = FB_PEM_LIMIT;
    bool loaded =
        cert && key &&
        nvs_get_str(nvs, "device_cert", cert, &cfg.servercert_len) == ESP_OK &&
        nvs_get_str(nvs, "device_key", key, &cfg.prvtkey_len) == ESP_OK &&
        cfg.servercert_len > 1 && cfg.prvtkey_len > 1;
    nvs_close(nvs);
    bool started = loaded && httpd_ssl_start(&s_server, &cfg) == ESP_OK;
    if (key) {
        for (size_t i = 0; i < FB_PEM_LIMIT; ++i)
            ((volatile char*)key)[i] = 0;
    }
    free(key);
    free(cert);
    return started;
}

/** \brief           Advertise only the local console, IPv4 always works alone.
 */
static void announce(const fb_esp_settings_t* cfg) {
    if (mdns_init() != ESP_OK)
        return;
    if (mdns_hostname_set(cfg->device) != ESP_OK ||
        mdns_service_add(cfg->device, cfg->secure ? "_https" : "_http", "_tcp",
                         cfg->secure ? 443 : 80, NULL, 0) != ESP_OK) {
        mdns_free();
        ESP_LOGW("network", "mDNS unavailable, use the OLED IP address");
    }
}

bool fb_esp_serve(const fb_esp_settings_t* cfg) {
    bool paired = cfg->secure && cfg->pairing[0];
    s_options = (fb_mobile_options_t){
        .name = cfg->device,
#ifdef FISHBOT_ROS
        .mode = "hybrid",
#else
        .mode = "mobile",
#endif
        .network = cfg->ap ? "SoftAP" : "STA",
        .mecanum = s_board_profile.g.type == FB_MECANUM_X,
        .motion = paired || cfg->local_manual,
        .pair_once = cfg->local_manual ? fb_esp_pair_once : NULL,
        .radio_submit = radio_submit,
        .local = false,
        .key = paired ? cfg->pairing : NULL,
        .random = esp_random,
        .config_version = cfg->version,
        .configure = paired ? configure : NULL};
    fb_mobile_init(&s_options);
    if (!start_server(cfg->secure))
        return false;
    static const httpd_uri_t s_home = {
        .uri = "/", .method = HTTP_GET, .handler = home};
    static const httpd_uri_t s_ws = {.uri = "/ws",
                                     .method = HTTP_GET,
                                     .handler = command,
                                     .is_websocket = true,
                                     .ws_pre_handshake_cb = origin,
                                     .ws_post_handshake_cb = attach};
    if (httpd_register_uri_handler(s_server, &s_home) != ESP_OK ||
        httpd_register_uri_handler(s_server, &s_ws) != ESP_OK ||
        xTaskCreatePinnedToCore(pulse, "web-pump", 3072, NULL, 3, NULL, 0) !=
            pdPASS) {
        httpd_ssl_stop(s_server);
        return false;
    }
    announce(cfg);
    return true;
}
