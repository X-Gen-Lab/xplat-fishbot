/**
 * \file            mobile_sdk.h
 * \brief           Narrow SDK contracts for the mobile transport fixture.
 * \author          FishBot maintainers
 */
#ifndef FB_TEST_MOBILE_SDK_H
#define FB_TEST_MOBILE_SDK_H

#include <arpa/inet.h>
#include <assert.h>
#include <netinet/tcp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>

typedef int esp_err_t;
typedef unsigned nvs_handle_t;
typedef unsigned esp_event_base_t;
typedef void (*esp_event_handler_t)(void*, esp_event_base_t, int32_t, void*);
typedef int esp_netif_t;
typedef int esp_netif_config_t;
typedef bool portMUX_TYPE;
typedef struct {
    struct {
        uint32_t addr;
    } ip, netmask;
} esp_netif_ip_info_t;
typedef struct {
    esp_netif_ip_info_t ip_info;
} ip_event_got_ip_t;
typedef struct {
    bool nvs_enable;
} wifi_init_config_t;
typedef union {
    struct {
        uint8_t ssid[32], password[64];
        struct {
            unsigned authmode;
        } threshold;
    } sta;
    struct {
        uint8_t ssid[32], password[64];
        unsigned max_connection, authmode, channel, ssid_len;
    } ap;
} wifi_config_t;

enum {
    ESP_FAIL = -1,
    ESP_OK = 0,
    pdPASS,
    NVS_READWRITE,
    NVS_READONLY,
    ESP_ERR_NVS_NOT_FOUND,
    WIFI_EVENT,
    IP_EVENT,
    WIFI_EVENT_STA_DISCONNECTED,
    WIFI_EVENT_AP_STADISCONNECTED,
    IP_EVENT_STA_GOT_IP,
    IP_EVENT_STA_LOST_IP,
    WIFI_STORAGE_RAM,
    WIFI_MODE_STA,
    WIFI_MODE_AP,
    WIFI_IF_STA,
    WIFI_IF_AP,
    WIFI_AUTH_WPA2_PSK,
    ESP_MAC_WIFI_STA,
    ESP_RST_SW,
    HTTP_GET,
    HTTPD_WS_CLIENT_WEBSOCKET,
    HTTPD_WS_TYPE_TEXT,
    HTTPD_SSL_TRANSPORT_INSECURE
};

#define RTC_NOINIT_ATTR
#define ESP_LOGW(...)                ((void)printf_if_unexpected(__VA_ARGS__))
#define ESP_LOGE(...)                ((void)printf_if_unexpected(__VA_ARGS__))
#define portMUX_INITIALIZER_UNLOCKED false
#define portENTER_CRITICAL(lock)     (assert(!*(lock)), *(lock) = true)
#define portEXIT_CRITICAL(lock)      (assert(*(lock)), *(lock) = false)
#define pdMS_TO_TICKS(ms)            (ms)
#define inet_aton(text, ip)          (inet_pton(AF_INET, (text), (ip)) == 1)
#define IPSTR                        "%s"
#define IP2STR(ip)                   ((ip)->addr ? "192.168.4.1" : "")

#define nvs_flash_init()                ESP_OK
#define ESP_NETIF_DEFAULT_WIFI_AP()     WIFI_MODE_AP
#define ESP_NETIF_DEFAULT_WIFI_STA()    WIFI_MODE_STA
#define WIFI_INIT_CONFIG_DEFAULT()      ((wifi_init_config_t){true})
#define esp_netif_init()                ESP_OK
#define esp_event_loop_create_default() ESP_OK

#define esp_wifi_init(c)        (assert(!(c)->nvs_enable), ESP_OK)
#define esp_wifi_set_storage(s) (assert((s) == WIFI_STORAGE_RAM), ESP_OK)
#define esp_wifi_set_mode(m)    (assert((m) == s_mode), ESP_OK)

#define esp_netif_attach_wifi_station(n)                   (assert(n), ESP_OK)
#define esp_netif_attach_wifi_ap(n)                        (assert(n), ESP_OK)
#define esp_wifi_set_default_wifi_sta_handlers()           ESP_OK
#define esp_wifi_set_default_wifi_ap_handlers()            ESP_OK
#define esp_wifi_start()                                   ESP_OK
#define esp_wifi_stop()                                    ESP_OK
#define esp_wifi_deinit()                                  ESP_OK
#define esp_wifi_clear_default_wifi_driver_and_handlers(n) (assert(n), ESP_OK)
#define esp_event_handler_unregister(a, b, c)              ESP_OK
#define esp_netif_destroy(n)                               ((void)(n))

extern unsigned s_mode;
void printf_if_unexpected(const char* tag, const char* text, ...);
int nvs_open(const char* ns, unsigned mode, nvs_handle_t* handle);
int nvs_get_str(nvs_handle_t handle, const char* key, char* dest, size_t* size);
int nvs_get_u8(nvs_handle_t handle, const char* key, uint8_t* value);
int nvs_get_u64(nvs_handle_t handle, const char* key, uint64_t* value);
int nvs_get_blob(nvs_handle_t h, const char* key, void* out, size_t* size);
int nvs_set_blob(nvs_handle_t h, const char* key, const void* p, size_t size);
int nvs_commit(nvs_handle_t handle);
void nvs_close(nvs_handle_t handle);
int esp_reset_reason(void);
int esp_read_mac(uint8_t* mac, int type);
int64_t esp_timer_get_time(void);
uint32_t esp_random(void);
uint32_t esp_rom_crc32_le(uint32_t value, const uint8_t* data, size_t size);
esp_netif_t* esp_netif_new(const esp_netif_config_t* cfg);
int esp_netif_get_ip_info(esp_netif_t* n, esp_netif_ip_info_t* out);
int esp_wifi_set_config(unsigned iface, const wifi_config_t* cfg);
int esp_wifi_connect(void);
int esp_event_handler_register(esp_event_base_t base, int32_t event,
                               esp_event_handler_t fn, void* arg);
int xTaskCreatePinnedToCore(void (*fn)(void*), const char* name, int stack,
                            void* arg, int pri, void* out, int core);
void vTaskDelay(unsigned ticks);
void vTaskDelete(void* arg);
void esp_restart(void);

typedef int httpd_handle_t;
typedef struct {
    int handle, fd;
    void* sess_ctx;
    void (*free_ctx)(void*);
} httpd_req_t;
typedef struct {
    struct {
        bool lru_purge_enable;
        unsigned core_id, stack_size, max_open_sockets;
        unsigned recv_wait_timeout, send_wait_timeout;
    } httpd;
    unsigned tls_handshake_timeout_ms, transport_mode;
    const uint8_t *servercert, *prvtkey_pem;
    size_t servercert_len, prvtkey_len;
} httpd_ssl_config_t;
typedef struct {
    const char* uri;
    int method;
    int (*handler)(httpd_req_t*);
    int (*ws_pre_handshake_cb)(httpd_req_t*);
    int (*ws_post_handshake_cb)(httpd_req_t*);
    bool is_websocket;
} httpd_uri_t;
typedef struct {
    int type;
    uint8_t* payload;
    size_t len;
    bool final;
} httpd_ws_frame_t;
#define HTTPD_SSL_CONFIG_DEFAULT()                                             \
    {                                                                          \
        .httpd = {.lru_purge_enable = true }                                   \
    }
int httpd_sess_trigger_close(int server, int fd);
#define httpd_req_to_sockfd(req)    ((req)->fd)
#define httpd_ws_get_fd_info(h, fd) HTTPD_WS_CLIENT_WEBSOCKET
#define httpd_resp_set_type(r, t)   ESP_OK
int httpd_resp_set_hdr(httpd_req_t* req, const char* header, const char* value);
#define httpd_resp_send(r, b, n) (assert((n) > 0), ESP_OK)
#define httpd_ssl_stop(h)        assert(h)
int fb_test_option(int fd, int level, int option, const void* value,
                   size_t size);
#define setsockopt(fd, l, o, v, n) fb_test_option(fd, l, o, v, n)
#define getpeername(fd, a, n)                                                  \
    (assert((fd) == 42), fb_test_peer((struct sockaddr_in*)(a), (n)))
#define shutdown(fd, mode)                  fb_test_shutdown(fd)
#define heap_caps_get_free_size(c)          30000
#define heap_caps_get_largest_free_block(c) 20000
#define uxTaskGetStackHighWaterMark(t)      3000
#define mdns_init()                         ESP_OK
#define mdns_hostname_set(h)                ESP_OK
#define mdns_free()                         ((void)0)

int fb_test_peer(struct sockaddr_in* peer, socklen_t* size);
int fb_test_shutdown(int fd);
int httpd_ssl_start(int* server, httpd_ssl_config_t* cfg);
int httpd_register_uri_handler(int server, const httpd_uri_t* route);
int httpd_req_get_hdr_value_str(httpd_req_t* req, const char* key, char* out,
                                size_t size);
int httpd_ws_recv_frame(httpd_req_t* req, httpd_ws_frame_t* f, size_t limit);
int httpd_ws_send_frame(httpd_req_t* req, httpd_ws_frame_t* f);
int httpd_ws_send_frame_async(int server, int fd, httpd_ws_frame_t* f);
int httpd_queue_work(int server, void (*fn)(void*), void* context);
int mdns_service_add(const char* name, const char* service, const char* proto,
                     int port, void* txt, unsigned size);

#endif
