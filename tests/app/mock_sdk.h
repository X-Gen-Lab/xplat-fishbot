/**
 * \file            mock_sdk.h
 * \brief           Narrow synchronous ESP-IDF task and timer fixtures.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_MOCK_SDK_H
#define FISHBOT_MOCK_SDK_H

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef int esp_err_t;
typedef int portMUX_TYPE;
typedef void* TaskHandle_t;
typedef void* esp_timer_handle_t;
typedef int xp_idf_i2c;
typedef int xp_idf_gpio;
typedef struct {
    void (*callback)(void*);
    void* arg;
    int dispatch_method;
    const char* name;
} esp_timer_create_args_t;

enum {
    ESP_OK,
    ESP_TIMER_TASK,
    MALLOC_CAP_INTERNAL,
    pdPASS,
    pdTRUE,
    portMAX_DELAY,
    portMUX_INITIALIZER_UNLOCKED = 0
};

#define pdMS_TO_TICKS(ms)        (ms)
#define ESP_LOGE(tag, ...)       fb_test_log(tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...)       fb_test_log(tag, __VA_ARGS__)
#define portENTER_CRITICAL(lock) assert((*(lock))++ == 0)
#define portEXIT_CRITICAL(lock)  assert(--(*(lock)) == 0)

extern xp_idf_i2c xp_device_imu_bus;
extern xp_idf_gpio xp_device_status_led;
bool xp_idf_i2c_init(const xp_idf_i2c* bus);
bool xp_idf_gpio_init(const xp_idf_gpio* led);
esp_err_t xp_idf_io_release_all(void);
void fb_test_log(const char* tag, const char* format, ...);
int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, TaskHandle_t* handle,
                            int cpu);
void xTaskNotifyGive(TaskHandle_t task);
unsigned ulTaskNotifyTake(int clear, int wait);
void vTaskSuspend(TaskHandle_t task);
void vTaskDelay(unsigned ms);
int64_t esp_timer_get_time(void);
esp_err_t esp_timer_create(const esp_timer_create_args_t* args,
                           esp_timer_handle_t* timer);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period);
esp_err_t esp_timer_delete(esp_timer_handle_t timer);
unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task);
unsigned heap_caps_get_minimum_free_size(int caps);
unsigned heap_caps_get_largest_free_block(int caps);

#endif
