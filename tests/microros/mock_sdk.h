/**
 * \file            mock_sdk.h
 * \brief           Host substitutes for the transport and executor.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_MICROROS_MOCK_SDK_H
#define FISHBOT_MICROROS_MOCK_SDK_H

#include <arpa/inet.h>
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Each resource has a position in the lifetime stack. */
enum {
    FB_NETIF = 1,
    FB_ATTACH,
    FB_INIT,
    FB_DISCONNECT,
    FB_IP,
    FB_START,
    FB_OPTIONS,
    FB_SUPPORT,
    FB_NODE,
    FB_PUBLISHER,
    FB_PERMITS,
    FB_COMMANDS,
    FB_EXECUTOR
};

int fb_test_fail(const char* label);
int fb_test_acquire(unsigned level, const char* label);
int fb_test_release(unsigned level, const char* label);

typedef bool portMUX_TYPE;
typedef unsigned nvs_handle_t;
typedef unsigned esp_event_base_t;
typedef void (*esp_event_handler_t)(void*, esp_event_base_t, int32_t, void*);
typedef int esp_netif_t;
typedef int esp_netif_config_t;
typedef struct {
    bool nvs_enable;
} wifi_init_config_t;
typedef struct {
    struct {
        uint8_t ssid[32], password[64];
    } sta;
} wifi_config_t;

enum {
    ESP_OK = 0,
    pdPASS = 1,
    NVS_READONLY,
    WIFI_EVENT,
    IP_EVENT,
    WIFI_EVENT_STA_DISCONNECTED,
    IP_EVENT_STA_GOT_IP,
    WIFI_STORAGE_RAM,
    WIFI_MODE_STA,
    WIFI_IF_STA
};

#define portMUX_INITIALIZER_UNLOCKED    false
#define portENTER_CRITICAL(lock)        (assert(!*(lock)), *(lock) = true)
#define portEXIT_CRITICAL(lock)         (assert(*(lock)), *(lock) = false)
#define pdMS_TO_TICKS(ms)               (ms)
#define ESP_LOGW(tag, fmt, result)      fb_test_log(result)
#define nvs_flash_init()                fb_test_fail("flash")
#define inet_aton(text, ip)             (inet_pton(AF_INET, (text), (ip)) == 1)
#define esp_netif_init()                fb_test_fail("stack")
#define esp_event_loop_create_default() fb_test_fail("loop")
#define ESP_NETIF_DEFAULT_WIFI_STA()    1
#define WIFI_INIT_CONFIG_DEFAULT()      ((wifi_init_config_t){true})
#define esp_netif_attach_wifi_station(n)                                       \
    (assert(n), fb_test_acquire(FB_ATTACH, "attach"))
#define esp_wifi_set_default_wifi_sta_handlers() fb_test_fail("defaults")
#define esp_wifi_init(c)                                                       \
    (assert(!(c)->nvs_enable), fb_test_acquire(FB_INIT, "init"))
#define esp_wifi_set_storage(s)                                                \
    (assert(s == WIFI_STORAGE_RAM), fb_test_fail("storage"))
#define esp_wifi_set_mode(m) (assert(m == WIFI_MODE_STA), fb_test_fail("mode"))
#define esp_wifi_start()     fb_test_acquire(FB_START, "start")
#define esp_wifi_stop()      fb_test_release(FB_START, "stop")
#define esp_wifi_deinit()    fb_test_release(FB_INIT, "deinit")
#define esp_wifi_clear_default_wifi_driver_and_handlers(n)                     \
    (assert(n), fb_test_release(FB_ATTACH, "clear"))

void fb_test_log(bool released);
int64_t esp_timer_get_time(void);
int nvs_open(const char* space, unsigned mode, nvs_handle_t* handle);
int nvs_get_str(nvs_handle_t handle, const char* key, char* value,
                size_t* size);
void nvs_close(nvs_handle_t handle);
esp_netif_t* esp_netif_new(const esp_netif_config_t* cfg);
void esp_netif_destroy(esp_netif_t* netif);
int esp_wifi_set_config(unsigned iface, const wifi_config_t* cfg);
int esp_event_handler_register(esp_event_base_t base, int32_t id,
                               esp_event_handler_t handler, void* arg);
int esp_event_handler_unregister(esp_event_base_t base, int32_t id,
                                 esp_event_handler_t handler);
int esp_wifi_connect(void);
int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, void* handle, int cpu);
void vTaskDelay(unsigned ticks);
void vTaskDelete(void* task);
void esp_fill_random(void* value, size_t len);

typedef int rcl_ret_t;
typedef int rcl_allocator_t;
typedef int rcl_init_options_t;
typedef int rmw_init_options_t;
typedef int rcl_node_t;
typedef int rcl_subscription_t;
typedef int rcl_publisher_t;
typedef int rclc_executor_t;
typedef struct {
    int context;
} rclc_support_t;
typedef struct {
    unsigned depth;
    bool reliable;
} rmw_qos_profile_t;

enum { RCL_RET_OK = 0, RMW_RET_OK = 0, RCL_RET_TIMEOUT = 2, ON_NEW_DATA };

#define ROSIDL_GET_MSG_TYPE_SUPPORT(pkg, kind, t) #t
#define RCL_MS_TO_NS(n)                           ((n)*1000000)

#define rmw_qos_profile_default     ((rmw_qos_profile_t){0, true})
#define rmw_qos_profile_sensor_data ((rmw_qos_profile_t){0, false})

#define rcl_get_default_allocator()                   1
#define rcl_get_zero_initialized_init_options()       0
#define rcl_get_zero_initialized_node()               0
#define rcl_get_zero_initialized_subscription()       0
#define rcl_get_zero_initialized_publisher()          0
#define rclc_executor_get_zero_initialized_executor() 0
#define rcl_init_options_init(o, a)                                            \
    (assert(a && !*(o)), fb_test_acquire(FB_OPTIONS, "options"))
#define rcl_init_options_get_rmw_init_options(o)                               \
    (fb_test_fail("rmw") ? NULL : (o))
#define rclc_support_init_with_options(s, c, v, o, a)                          \
    fb_test_acquire(FB_SUPPORT, "support")
#define rclc_node_init_default(n, name, ns, s) fb_test_acquire(FB_NODE, "node")
#define rclc_executor_init(e, c, n, a)                                         \
    (assert((n) == 2), fb_test_acquire(FB_EXECUTOR, "executor"))
#define rcl_context_get_rmw_context(ctx) (ctx)

#define rclc_executor_fini(e)    fb_test_release(FB_EXECUTOR, "end-executor")
#define rcl_publisher_fini(p, n) fb_test_release(FB_PUBLISHER, "end-publisher")
#define rcl_node_fini(n)         fb_test_release(FB_NODE, "end-node")
#define rclc_support_fini(s)     fb_test_release(FB_SUPPORT, "end-support")
#define rcl_init_options_fini(o) fb_test_release(FB_OPTIONS, "end-options")

int rmw_uros_options_set_udp_address(const char* ip, const char* port,
                                     rmw_init_options_t* opts);
int rmw_uros_ping_agent_options(int ms, int tries, rmw_init_options_t* opts);
int rclc_publisher_init_best_effort(rcl_publisher_t* pub, rcl_node_t* node,
                                    const char* type, const char* topic);
int rclc_subscription_init(rcl_subscription_t* sub, rcl_node_t* node,
                           const char* type, const char* topic,
                           const rmw_qos_profile_t* qos);
int rclc_executor_add_subscription(rclc_executor_t* exec,
                                   rcl_subscription_t* sub, void* msg,
                                   void (*callback)(const void*), int kind);
int rmw_uros_sync_session(int timeout);
bool rmw_uros_epoch_synchronized(void);
int64_t rmw_uros_epoch_nanos(void);
int rclc_executor_spin_some(rclc_executor_t* exec, int timeout);
int rcl_publish(rcl_publisher_t* pub, const void* msg, void* alloc);
void rmw_uros_set_context_entity_destroy_session_timeout(int* context, int ms);
int rcl_subscription_fini(rcl_subscription_t* sub, rcl_node_t* node);

#endif
