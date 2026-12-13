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
#define SENS_SAR_DATE_V           0x0fffffffu
#define REG_GET_FIELD(reg, field) fb_test_sar_date()
uint32_t fb_test_sar_date(void);
typedef int adc_channel_t;
typedef int adc_unit_t;
typedef void* adc_oneshot_unit_handle_t;
typedef void* adc_cali_handle_t;
enum { ADC_ATTEN_DB_12 = 3, ADC_BITWIDTH_DEFAULT = 0 };
typedef struct {
    int unit_id;
} adc_oneshot_unit_init_cfg_t;
typedef struct {
    int bitwidth, atten;
} adc_oneshot_chan_cfg_t;
typedef struct {
    int unit_id, chan, atten, bitwidth;
} adc_cali_curve_fitting_config_t;
int adc_oneshot_io_to_channel(int pin, int* unit, int* channel);
int adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* cfg, void** out);
int adc_oneshot_config_channel(void* adc, int chan,
                               const adc_oneshot_chan_cfg_t* cfg);
int adc_cali_create_scheme_curve_fitting(
    const adc_cali_curve_fitting_config_t* cfg, void** cal);
int adc_oneshot_del_unit(void* adc);
int adc_oneshot_read(void* adc, int channel, int* value);
int adc_cali_raw_to_voltage(void* cal, int raw, int* mv);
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
