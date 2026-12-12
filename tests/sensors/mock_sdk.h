/**
 * \file            mock_sdk.h
 * \brief           ESP-IDF surface used by the sensor owner on host.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_SENSOR_MOCK_SDK_H
#define FISHBOT_SENSOR_MOCK_SDK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef unsigned TickType_t;
typedef int BaseType_t;
typedef int esp_err_t;
typedef struct fb_queue* QueueHandle_t;
typedef struct {
    unsigned selector;
} xp_idf_i2c;
typedef int xp_idf_gpio;
typedef void* i2c_master_bus_handle_t;
typedef void* rmt_channel_handle_t;
typedef struct {
    unsigned duration0 : 15;
    unsigned level0    : 1;
    unsigned duration1 : 15;
    unsigned level1    : 1;
} rmt_symbol_word_t;
typedef struct {
    int gpio_num, clk_src;
    unsigned resolution_hz, mem_block_symbols;
} rmt_rx_channel_config_t;
typedef struct {
    unsigned signal_range_min_ns, signal_range_max_ns;
} rmt_receive_config_t;
typedef struct {
    size_t num_symbols;
    rmt_symbol_word_t* received_symbols;
} rmt_rx_done_event_data_t;
typedef struct {
    bool (*on_recv_done)(rmt_channel_handle_t, const rmt_rx_done_event_data_t*,
                         void*);
} rmt_rx_event_callbacks_t;

enum {
    ESP_OK = 0,
    pdFALSE = 0,
    pdTRUE = 1,
    pdPASS = 1,
    GPIO_MODE_OUTPUT,
    RMT_CLK_SRC_DEFAULT
};

#define pdMS_TO_TICKS(ms)  (ms)
#define ESP_LOGW(tag, ...) fb_test_log(tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...) fb_test_log(tag, __VA_ARGS__)

void fb_test_log(const char* tag, const char* format, ...);
int64_t esp_timer_get_time(void);
void esp_rom_delay_us(unsigned us);
QueueHandle_t xQueueCreate(unsigned depth, size_t size);
int xQueuePeek(QueueHandle_t queue, void* out, unsigned timeout);
int xQueueReceive(QueueHandle_t queue, void* out, unsigned timeout);
int xQueueOverwrite(QueueHandle_t queue, const void* value);
int xQueueOverwriteFromISR(QueueHandle_t queue, const void* value, int* wake);
int xQueueReset(QueueHandle_t queue);
void vQueueDelete(QueueHandle_t queue);
int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, void* handle, int cpu);
unsigned xTaskGetTickCount(void);
int xTaskDelayUntil(TickType_t* last, unsigned period);
unsigned uxTaskGetStackHighWaterMark(void* handle);
int gpio_set_level(int gpio, int level);
int gpio_set_direction(int gpio, int mode);
int xp_idf_gpio_write(const xp_idf_gpio* led, int level);
int i2c_master_get_bus_handle(unsigned selector, i2c_master_bus_handle_t* bus);
int i2c_master_probe(i2c_master_bus_handle_t bus, unsigned address,
                     int timeout);
int xp_idf_i2c_transfer(const xp_idf_i2c* bus, uint8_t addr, const uint8_t* tx,
                        size_t tx_len, uint8_t* rx, size_t rx_len, int timeout);
int rmt_new_rx_channel(const rmt_rx_channel_config_t* config,
                       rmt_channel_handle_t* channel);
int rmt_rx_register_event_callbacks(rmt_channel_handle_t channel,
                                    const rmt_rx_event_callbacks_t* callbacks,
                                    void* arg);
int rmt_enable(rmt_channel_handle_t channel);
int rmt_disable(rmt_channel_handle_t channel);
int rmt_del_channel(rmt_channel_handle_t channel);
int rmt_receive(rmt_channel_handle_t channel, void* data, size_t size,
                const rmt_receive_config_t* config);

#endif
