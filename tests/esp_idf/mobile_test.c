/**
 * \file            mobile_test.c
 * \brief           Exercise the real Wi-Fi owner, SDK handlers and gateway.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */
#include "app.h"
#include "esp_mobile.h"
#include "mobile.h"
#include "network.h"
#include <setjmp.h>
#include <stdlib.h>

unsigned s_mode;
static const char* s_case;
static char s_key[24], s_input[600], s_output[FB_OUTPUT];
static bool s_page_closed, s_close_header;
static unsigned s_headers;
static bool s_reset, s_busy, s_external, s_cross, s_closed;
static unsigned s_commits, s_stops, s_delay, s_sends, s_queued, s_starts;
static int s_net;
static uint8_t s_record[128];
static size_t s_size;
static jmp_buf s_end;
static const httpd_uri_t *s_ws, *s_home;
static esp_event_handler_t s_events[16];
static void (*s_worker)(void*), (*s_pump)(void*), (*s_reboot)(void*),
    (*s_pending)(void*);

__asm__(".pushsection .rodata\n.global _binary_console_gz_start\n"
        "_binary_console_gz_start:\n.byte 0\n"
        ".global _binary_console_gz_end\n_binary_console_gz_end:\n"
        ".popsection\n");

static bool test(const char* name) {
    return !strcmp(name, s_case);
}

static bool station(void) {
    return test("sta") || test("lost") || test("retry") || test("apchange");
}

void printf_if_unexpected(const char* tag, const char* text, ...) {
    (void)tag;
    (void)text;
}

int nvs_open(const char* ns, unsigned mode, nvs_handle_t* handle) {
    assert(!strcmp(ns, "fishbot"));
    *handle = mode;
    return ESP_OK;
}
void nvs_close(nvs_handle_t h) {
    assert(h == NVS_READWRITE || h == NVS_READONLY);
}

int nvs_get_str(nvs_handle_t h, const char* key, char* dest, size_t* size) {
    (void)h;
    const char* input = s_key;
    if (!strcmp(key, "agent"))
        input = "192.0.2.1";
    if (!strcmp(key, "ssid")) {
        if (!station())
            return ESP_ERR_NVS_NOT_FOUND;
        input = "test";
    }
    if (!strcmp(key, "ap_key")) {
        if (test("missing"))
            return ESP_ERR_NVS_NOT_FOUND;
        if (test("short"))
            input = "short";
    }
    if (!strcmp(key, "pair_key") && test("auth"))
        input = "invalid";
    if (!strcmp(key, "device_key") && test("badcert"))
        return ESP_ERR_NVS_NOT_FOUND;
    assert(*size > strlen(input));
    *size = strlen(input) + 1;
    memcpy(dest, input, *size);
    return ESP_OK;
}

int nvs_get_u8(nvs_handle_t h, const char* key, uint8_t* value) {
    assert(h == NVS_READWRITE && !strcmp(key, "dev_http"));
    if (test("manual") || test("mismatch"))
        return ESP_ERR_NVS_NOT_FOUND;
    *value = test("dev") || test("conflict");
    return ESP_OK;
}

int nvs_get_u64(nvs_handle_t h, const char* key, uint64_t* value) {
    assert(h == NVS_READWRITE && !strcmp(key, "manual_ap"));
    if (!test("manual") && !test("mismatch") && !test("conflict"))
        return ESP_ERR_NVS_NOT_FOUND;
    *value = UINT64_C(0x4d01abababababab) + (unsigned)test("mismatch");
    return ESP_OK;
}

int nvs_get_blob(nvs_handle_t h, const char* key, void* out, size_t* size) {
    assert(h == NVS_READWRITE && !strcmp(key, "mobile_cfg"));
    if (test("corrupt")) {
        memset(out, 0xFF, *size);
        return ESP_OK;
    }
    if (!s_size)
        return ESP_ERR_NVS_NOT_FOUND;
    assert(*size == s_size);
    memcpy(out, s_record, s_size);
    return ESP_OK;
}

int nvs_set_blob(nvs_handle_t h, const char* key, const void* p, size_t size) {
    assert(s_reset && h == NVS_READWRITE && !strcmp(key, "mobile_cfg"));
    assert(size <= sizeof s_record);
    memcpy(s_record, p, size);
    s_size = size;
    return ESP_OK;
}

int nvs_commit(nvs_handle_t h) {
    assert(h == NVS_READWRITE && s_reset);
    ++s_commits;
    return test("nvs") ? ESP_FAIL : ESP_OK;
}

int esp_reset_reason(void) {
    return s_reset && !test("power") ? ESP_RST_SW : 0;
}

int esp_read_mac(uint8_t* mac, int type) {
    assert(type == ESP_MAC_WIFI_STA);
    memset(mac, 0xab, 6);
    return ESP_OK;
}

int64_t esp_timer_get_time(void) {
    return 123456;
}

uint32_t esp_random(void) {
    static uint32_t s_n;
    return ++s_n;
}

uint32_t esp_rom_crc32_le(uint32_t value, const uint8_t* data, size_t size) {
    while (size--) {
        value ^= *data++;
        for (unsigned j = 0; j < 8; ++j)
            value = (value >> 1) ^ ((value & 1u) ? 0xedb88320u : 0u);
    }
    return value;
}

esp_netif_t* esp_netif_new(const esp_netif_config_t* cfg) {
    s_mode = *cfg;
    assert(s_mode == (station() ? WIFI_MODE_STA : WIFI_MODE_AP));
    return &s_net;
}

int esp_netif_get_ip_info(esp_netif_t* n, esp_netif_ip_info_t* out) {
    assert(n == &s_net);
    out->ip.addr = inet_addr("192.168.4.1");
    out->netmask.addr = inet_addr("255.255.255.0");
    return ESP_OK;
}

int esp_wifi_set_config(unsigned iface, const wifi_config_t* cfg) {
    if (station()) {
        assert(iface == WIFI_IF_STA);
        assert(cfg->sta.threshold.authmode == WIFI_AUTH_WPA2_PSK);
        assert(!strcmp((char*)cfg->sta.ssid, "test"));
    } else {
        assert(iface == WIFI_IF_AP && cfg->ap.authmode == WIFI_AUTH_WPA2_PSK);
        assert(!strcmp((char*)cfg->ap.ssid, "FISHBOT-ABABABABABAB"));
        assert(!strcmp((char*)cfg->ap.password, s_key));
    }
    return ESP_OK;
}

int esp_wifi_connect(void) {
    return ESP_FAIL;
}

int esp_event_handler_register(esp_event_base_t base, int32_t event,
                               esp_event_handler_t fn, void* arg) {
    assert(!arg && !s_events[event] &&
           (base == WIFI_EVENT || base == IP_EVENT));
    s_events[event] = fn;
    return ESP_OK;
}

int xTaskCreatePinnedToCore(void (*fn)(void*), const char* name, int stack,
                            void* arg, int pri, void* out, int core) {
    assert(core == 0 && pri < 18 && stack >= 3072 && !out && !arg);
    if (!strcmp(name, "web-pump")) {
        if (test("unavailable"))
            return 0;
        s_pump = fn;
    } else if (!strcmp(name, "fb-config")) {
        if (test("rollback"))
            return 0;
        s_reboot = fn;
    } else {
        assert(!s_worker);
        s_worker = fn;
    }
    return pdPASS;
}

void esp_restart(void) {
    abort();
}
void vTaskDelete(void* arg) {
    assert(!arg && test("retry"));
    longjmp(s_end, 1);
}
void vTaskDelay(unsigned ticks) {
    assert(ticks == 20 || ticks == 1000);
    if (++s_delay > (ticks == 20 ? 2 : 30))
        longjmp(s_end, 1);
}

bool fb_snapshot(fb_control_snapshot_t* c, fb_readings_t* r) {
    *c = (fb_control_snapshot_t){.state = FB_IDLE,
                                 .local_manual = fb_mobile_manual(),
                                 .channel_mask = fb_mobile_manual() ? 15u : 1u,
                                 .stationary = true,
                                 .sample_us = 123450,
                                 .disabled = !s_busy};
    *r = (fb_readings_t){.imu_status = FB_NO_DEVICE,
                         .sonar_status = FB_NO_DEVICE};
    return true;
}

bool fb_mobile_submit(const fb_mailbox_t* msg) {
    assert(msg->revoke && !msg->has_enable && !msg->has_drive);
    ++s_stops;
    return true;
}

void fb_link_status(const fb_link_t* l) {
    assert(!l->synced);
}
void fb_link_session(uint64_t session) {
    assert(!session);
}
bool fb_session_run(const char* agent, uint32_t generation) {
    (void)generation;
    assert(*agent);
    return true;
}

int fb_test_peer(struct sockaddr_in* peer, socklen_t* n) {
    assert(*n == sizeof *peer);
    peer->sin_family = AF_INET;
    peer->sin_addr.s_addr = inet_addr(s_external ? "192.0.2.1" : "192.168.4.2");
    return 0;
}

static bool s_fail_nodelay;
static unsigned s_immediate;
int fb_test_option(int fd, int level, int option, const void* value,
                   size_t size) {
    assert(fd >= 0 && value);
    if (level == IPPROTO_TCP) {
        assert(test("manual") && option == TCP_NODELAY && size == sizeof(int) &&
               *(const int*)value == 1);
        ++s_immediate;
        return s_fail_nodelay ? -1 : 0;
    }
    assert(level == SOL_SOCKET && size == sizeof(struct timeval));
    const struct timeval* limit = value;
    assert(!limit->tv_sec &&
           ((option == SO_SNDTIMEO && limit->tv_usec == 80000) ||
            (option == SO_RCVTIMEO && limit->tv_usec == 250000)));
    return 0;
}

int fb_test_shutdown(int fd) {
    assert(fd == 42);
    s_closed = true;
    return 0;
}

int httpd_resp_set_hdr(httpd_req_t* req, const char* header,
                       const char* value) {
    assert(req && ++s_headers <= 8);
    if (!strcmp(header, "Connection"))
        s_close_header = !strcmp(value, "close");
    return ESP_OK;
}

int httpd_sess_trigger_close(int server, int fd) {
    assert(server == 1 && fd == 42);
    s_page_closed = true;
    return ESP_OK;
}

int httpd_ssl_start(int* server, httpd_ssl_config_t* cfg) {
    ++s_starts;
    assert(!cfg->httpd.lru_purge_enable);
    assert(cfg->httpd.core_id == 0 && cfg->httpd.max_open_sockets == 2);
    assert((cfg->transport_mode == HTTPD_SSL_TRANSPORT_INSECURE) ==
           (test("dev") || test("manual")));
    if (!test("dev") && !test("manual"))
        assert(cfg->prvtkey_len && cfg->servercert_len);
    *server = 1;
    return test("tls") ? ESP_FAIL : ESP_OK;
}

int httpd_register_uri_handler(int server, const httpd_uri_t* route) {
    assert(server == 1 && route->method == HTTP_GET);
    if (route->is_websocket)
        s_ws = route;
    else
        s_home = route;
    return ESP_OK;
}

int httpd_req_get_hdr_value_str(httpd_req_t* req, const char* key, char* out,
                                size_t size) {
    assert(req->fd == 42);
    const char* host = "192.168.4.1";
    if (!strcmp(key, "Origin"))
        return snprintf(out, size, "%s://%s",
                        (test("dev") || test("manual")) ? "http" : "https",
                        s_cross ? "other" : host) > 0
                   ? ESP_OK
                   : ESP_FAIL;
    assert(!strcmp(key, "Host"));
    strcpy(out, host);
    return ESP_OK;
}

int httpd_ws_recv_frame(httpd_req_t* req, httpd_ws_frame_t* f, size_t limit) {
    assert(req->sess_ctx && limit == FB_INPUT);
    if (strlen(s_input) > limit)
        return ESP_FAIL;
    f->final = true;
    f->type = HTTPD_WS_TYPE_TEXT;
    f->len = strlen(s_input);
    memcpy(f->payload, s_input, f->len);
    return ESP_OK;
}

int httpd_ws_send_frame(httpd_req_t* req, httpd_ws_frame_t* f) {
    assert(req->sess_ctx && f->len < FB_OUTPUT);
    memcpy(s_output, f->payload, f->len);
    s_output[f->len] = 0;
    return ESP_OK;
}

int httpd_ws_send_frame_async(int server, int fd, httpd_ws_frame_t* f) {
    assert(server == 1 && fd == 42 && f->len < FB_OUTPUT);
    assert(strstr((const char*)f->payload, "TELEMETRY"));
    ++s_sends;
    return test("pump") ? ESP_FAIL : ESP_OK;
}

int httpd_queue_work(int server, void (*fn)(void*), void* context) {
    assert(server == 1 && !context && !s_pending);
    ++s_queued;
    s_pending = fn;
    return ESP_OK;
}

int mdns_service_add(const char* name, const char* service, const char* proto,
                     int port, void* txt, unsigned size) {
    assert(!strcmp(name, "FISHBOT-ABABABABABAB") && !strcmp(proto, "_tcp"));
    bool http = test("dev") || test("manual");
    assert(!strcmp(service, http ? "_http" : "_https"));
    assert(port == (http ? 80 : 443) && !txt && !size);
    return test("mdns") ? ESP_FAIL : ESP_OK;
}

/** \brief           Simulate only SDK boot boundaries around retained bytes. */
static void check_config(void) {
    bool ap = test("apchange");
    assert(!fb_esp_change(ap, "next", s_key, 1));
    assert(!fb_esp_change(ap, "next", "short", 2));
    s_busy = true;
    assert(!fb_esp_change(ap, "next", s_key, 2));
    s_busy = false;
    bool changed = fb_esp_change(ap, "next", s_key, 2);
    assert(changed == !test("rollback") && s_stops == 1 && !s_commits);
    if (changed)
        assert(s_reboot && !fb_esp_change(ap, "next", s_key, 2));
    s_reset = true;
    wifi_config_t wifi = {0};
    const fb_esp_settings_t* settings = fb_esp_settings(NVS_READWRITE, &wifi);
    if (test("power") || test("rollback"))
        assert(settings && settings->version == 1 && !s_commits);
    else if (test("nvs"))
        assert(!settings && s_commits == 1);
    else {
        assert(settings && settings->ap == ap && settings->version == 2 &&
               s_commits == 1);
        if (!ap)
            assert(!strcmp((char*)wifi.sta.ssid, "next"));
        assert(fb_esp_settings(NVS_READWRITE, &wifi)->version == 2 &&
               s_commits == 1);
    }
}

int main(int argc, char** argv) {
    assert(argc == 2);
    s_case = argv[1];
    memset(s_key, 'X', sizeof s_key - 1);
    fb_mobile_start();
    fb_mobile_start();
    bool reject = test("mismatch") || test("conflict");
#ifdef FISHBOT_ROS
    reject = reject || test("manual");
#endif
    if (reject || test("missing") || test("short") || test("corrupt")) {
        assert(!s_worker && !s_ws);
        return 0;
    }
    assert(s_worker);
    fb_panel_input_t info = {0};
    fb_mobile_panel(&info);
    if (test("badcert") || test("tls") || test("unavailable")) {
        assert(!info.web.available && !s_pump && s_starts <= 1);
        return 0;
    }
    assert(info.web.available && s_pump && s_ws && s_home && s_starts == 1);
    if (test("retry")) {
        if (!setjmp(s_end))
            s_worker(NULL);
        assert(s_reboot && s_stops && s_delay < 30);
        s_reset = true;
        wifi_config_t cfg = {0};
        assert(fb_esp_settings(NVS_READWRITE, &cfg)->ap);
        return 0;
    }
    if (station()) {
        ip_event_got_ip_t ip;
        esp_netif_get_ip_info(&s_net, &ip.ip_info);
        s_events[IP_EVENT_STA_GOT_IP](NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, &ip);
    }
    if (test("config") || test("power") || test("apchange") ||
        test("rollback") || test("nvs")) {
        check_config();
        return 0;
    }
    httpd_req_t req = {.handle = 1, .fd = 42};
    assert(s_home->handler(&req) == ESP_OK && s_page_closed && s_close_header);
    s_external = true;
    assert(s_home->handler(&req) == ESP_FAIL);
    s_external = false;
    s_cross = true;
    assert(s_ws->ws_pre_handshake_cb(&req) == ESP_FAIL);
    s_cross = false;
    assert(s_ws->ws_pre_handshake_cb(&req) == ESP_OK);
    assert(s_ws->ws_post_handshake_cb);
    if (test("manual")) {
        s_fail_nodelay = true;
        assert(s_ws->ws_post_handshake_cb(&req) == ESP_FAIL && !req.sess_ctx &&
               s_immediate == 1);
        s_fail_nodelay = false;
    }
    assert(s_ws->ws_post_handshake_cb(&req) == ESP_OK);
    assert(s_immediate == (test("manual") ? 2u : 0u));
    strcpy(s_input, "{\"v\":1,\"type\":\"HELLO\",\"id\":1}");
    assert(s_ws->handler(&req) == ESP_OK && strstr(s_output, "DEVICE_INFO") &&
           strstr(s_output, "\"mecanum\":true") &&
           strstr(s_output, "\"commissioned\":false") &&
           strstr(s_output,
                  test("manual") ? "\"motion\":true" : "\"motion\":false") &&
           !strstr(s_output, s_key));
    if (test("manual")) {
        char pin[16];
        snprintf(pin, sizeof pin, "%u", info.web.pin);
        assert(strlen(pin) == 8 && !strstr(s_output, pin) &&
               strstr(s_output, "\"manual\":true") &&
               strstr(s_output, "\"configurable\":false") &&
               strstr(s_output, "\"authenticated\":false"));
        const char* session = strstr(s_output, "\"session\":");
        assert(session);
        unsigned long long id = 0;
        assert(sscanf(session, "\"session\":%llu", &id) == 1 && id);
        snprintf(
            s_input, sizeof s_input,
            "{\"v\":1,\"type\":\"CLAIM_CONTROL\",\"id\":2,\"session\":%llu}",
            id);
        assert(s_ws->handler(&req) == ESP_OK &&
               strstr(s_output, "\"code\":\"AUTH\""));
        snprintf(s_input, sizeof s_input,
                 "{\"v\":1,\"type\":\"AUTH\",\"id\":3,\"session\":%llu,\"key\":"
                 "\"%s\"}",
                 id, pin);
        assert(s_ws->handler(&req) == ESP_OK && strstr(s_output, "\"ACK\""));
        fb_panel_input_t next = {0};
        fb_mobile_panel(&next);
        assert(next.web.pin && next.web.pin != info.web.pin &&
               !fb_esp_pair_once(pin) && !s_stops);
        assert(!fb_esp_change(false, "next", s_key, 2));
    } else {
        assert(!fb_mobile_manual() && !info.web.pin);
    }
    if (test("dev") || test("auth")) {
        assert(strstr(s_output, "\"configurable\":false"));
        assert(!fb_esp_change(false, "next", s_key, 2));
    }
    if (test("busy")) {
        httpd_req_t peer = {.handle = 1, .fd = 43},
                    third = {.handle = 1, .fd = 44};
        assert(s_ws->ws_post_handshake_cb(&peer) == ESP_OK);
        assert(s_ws->ws_post_handshake_cb(&third) == ESP_FAIL);
        peer.free_ctx(peer.sess_ctx);
    }
    if (test("lost") || test("stale")) {
        uint32_t epoch;
        assert(fb_esp_online(&epoch));
        int id =
            station() ? IP_EVENT_STA_LOST_IP : WIFI_EVENT_AP_STADISCONNECTED;
        s_events[id](NULL, station() ? IP_EVENT : WIFI_EVENT, id, NULL);
        assert(!fb_esp_submit(epoch, &(fb_mailbox_t){.session = 7}));
        assert(!fb_esp_submit(epoch, &(fb_mailbox_t){.has_enable = true}));
        assert(!fb_esp_submit(epoch, &(fb_mailbox_t){.has_drive = true}));
        assert(s_stops && s_ws->handler(&req) == ESP_FAIL);
        if (station()) {
            fb_mobile_panel(&info);
            assert(!info.web.address[0]);
        }
    }
    if (test("release")) {
        req.free_ctx(req.sess_ctx);
        req.sess_ctx = NULL;
        assert(s_ws->ws_post_handshake_cb(&req) == ESP_OK);
        assert(s_ws->handler(&req) == ESP_OK &&
               strstr(s_output, "DEVICE_INFO"));
    }
    if (test("deny")) {
        memset(s_input, 'A', FB_INPUT + 1);
        assert(s_ws->handler(&req) == ESP_FAIL);
    }
    if (!setjmp(s_end))
        s_pump(NULL);
    assert(s_pending && s_queued == 1);
    s_pending(NULL);
    assert(s_sends == !(test("lost") || test("stale")));
    assert(s_closed == (test("pump") || test("lost") || test("stale")));
    req.free_ctx(req.sess_ctx);
    return 0;
}
