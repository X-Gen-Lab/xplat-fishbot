/**
 * \file            sensor_test.c
 * \brief           Schedule the production sensing loop with synthetic I/O.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/board.h"
#include "mock_sdk.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdlib.h>
#include <string.h>

struct fb_queue {
    bool live, full;
    size_t size;
    uint8_t data[sizeof(fb_readings_t)];
};

static struct fb_queue s_sensor, s_echo;
static const char* s_case;
static unsigned s_tick, s_led_calls, s_views, s_imu_reads;
static unsigned s_oled_ops, s_transfers, s_fail_at, s_probes;
static unsigned s_receives, s_enables, s_disables, s_delays, s_on;
static unsigned s_page, s_col;
static uint64_t s_now = 1000000;
static bool s_armed, s_failed, s_display_failed, s_released;
static xp_idf_i2c s_bus;
static xp_idf_gpio s_led;
static int s_channel;
static void (*s_task)(void*);
static rmt_rx_event_callbacks_t s_callbacks;
static rmt_symbol_word_t* s_buffer;
static jmp_buf s_done;
static fb_frame_t s_glass;
static fb_panel_input_t s_view;

/** \brief           Each invocation gets fresh device and product state. */
static bool fail(const char* name) {
    return strcmp(s_case, name) == 0;
}

static int s_adc, s_cal;
static bool s_adc_released;

uint32_t fb_test_sar_date(void) {
    if (fail("adc-absent"))
        return 0;
    return fail("adc-floating") ? SENS_SAR_DATE_V : 0x2101180u;
}

int adc_oneshot_io_to_channel(int pin, int* unit, int* channel) {
    assert(pin == 14);
    *unit = 1;
    *channel = 3;
    return 0;
}

int adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* cfg, void** out) {
    assert(cfg->unit_id == 1);
    *out = &s_adc;
    return fail("adc-fail");
}

int adc_oneshot_config_channel(void* adc, int chan,
                               const adc_oneshot_chan_cfg_t* cfg) {
    assert(adc == &s_adc && chan == 3 && cfg->atten == ADC_ATTEN_DB_12);
    return 0;
}

int adc_cali_create_scheme_curve_fitting(
    const adc_cali_curve_fitting_config_t* cfg, void** cal) {
    assert(cfg->chan == 3 && cfg->unit_id == 1 &&
           cfg->atten == ADC_ATTEN_DB_12);
    *cal = &s_cal;
    return fail("adc-cal");
}

int adc_oneshot_del_unit(void* adc) {
    assert(adc == &s_adc && !s_adc_released);
    assert(fail("adc-cal") || fail("adc-absent") || fail("adc-floating"));
    s_adc_released = true;
    return 0;
}

int adc_oneshot_read(void* adc, int channel, int* value) {
    static unsigned s_reads;
    assert(adc == &s_adc && channel == 3 && !s_adc_released);
    assert(!fail("adc-absent") && !fail("adc-floating"));
    if (fail("adc-gap") && s_tick >= 32 && s_tick < 40)
        return -1;
    bool usb = fail("usb") || (fail("adc-drop") && s_tick == 30);
    *value = fail("adc-clip") ? 4095
             : ++s_reads % 3  ? (usb ? 970 : 2330)
                              : 1100;
    return 0;
}

int adc_cali_raw_to_voltage(void* cal, int raw, int* mv) {
    assert(cal == &s_cal);
    *mv = raw;
    return 0;
}

void fb_test_log(const char* tag, const char* format, ...) {
    assert(tag && format);
}

QueueHandle_t xQueueCreate(unsigned depth, size_t size) {
    bool sensor = size == sizeof(fb_readings_t);
    assert(depth == 1 && (sensor || size == sizeof(size_t)));
    if (fail(sensor ? "sensor-queue" : "queue") && !s_failed) {
        s_failed = true;
        return NULL;
    }
    QueueHandle_t queue = sensor ? &s_sensor : &s_echo;
    assert(!queue->live);
    *queue = (struct fb_queue){.live = true, .size = size};
    return queue;
}

int xQueuePeek(QueueHandle_t queue, void* out, unsigned timeout) {
    assert(queue->live && !timeout);
    if (!queue->full) {
        return pdFALSE;
    }
    memcpy(out, queue->data, queue->size);
    return pdTRUE;
}

int xQueueReceive(QueueHandle_t queue, void* out, unsigned timeout) {
    int result = xQueuePeek(queue, out, timeout);
    queue->full = false;
    return result;
}

int xQueueOverwrite(QueueHandle_t queue, const void* value) {
    assert(queue->live);
    queue->full = true;
    memcpy(queue->data, value, queue->size);
    return pdTRUE;
}

int xQueueOverwriteFromISR(QueueHandle_t queue, const void* value, int* wake) {
    assert(queue == &s_echo && *wake == pdFALSE);
    *wake = pdTRUE;
    return xQueueOverwrite(queue, value);
}

int xQueueReset(QueueHandle_t queue) {
    assert(queue == &s_echo && queue->live);
    if (fail("reset")) {
        return pdFALSE;
    }
    queue->full = false;
    return pdTRUE;
}

void vQueueDelete(QueueHandle_t queue) {
    assert(queue->live);
    queue->live = false;
}

int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, void* handle, int cpu) {
    assert(!s_task && task && !arg && !handle && cpu == 0 && priority == 4);
    assert(!strcmp(name, "sensors") && stack == 5120);
    if (fail("task") && !s_failed) {
        s_failed = true;
        return pdFALSE;
    }
    s_task = task;
    return pdPASS;
}

int64_t esp_timer_get_time(void) {
    return (int64_t)s_now;
}

unsigned xTaskGetTickCount(void) {
    return s_tick * 10;
}

unsigned uxTaskGetStackHighWaterMark(void* handle) {
    assert(!handle);
    return 200;
}

void esp_rom_delay_us(unsigned us) {
    assert(us == 12);
    ++s_delays;
}

int gpio_set_level(int gpio, int level) {
    assert(gpio == 21);
    if (!s_receives) {
        assert(!level);
        return fail("line");
    }
    return fail(level ? "high" : "low");
}

int gpio_set_direction(int gpio, int mode) {
    assert(gpio == 21 && mode == GPIO_MODE_OUTPUT);
    return fail("direction");
}

int xp_idf_gpio_write(const xp_idf_gpio* led, int level) {
    assert(led == &s_led);
    bool fault = s_view.state == FB_FAULT;
    int expected =
        s_view.state == FB_RUN || (s_now / (fault ? 100000 : 500000)) % 2;
    assert(level == expected);
    ++s_led_calls;
    return fail("led");
}

int i2c_master_get_bus_handle(unsigned selector, i2c_master_bus_handle_t* bus) {
    assert(selector == s_bus.selector);
    *bus = &s_bus;
    return fail("handle");
}

int i2c_master_probe(i2c_master_bus_handle_t bus, unsigned address,
                     int timeout) {
    assert(bus == &s_bus && address == 0x3c && timeout == 5);
    ++s_probes;
    ++s_oled_ops;
    return fail("probe");
}

/** \brief           Apply each successful cursor/data write to mock glass. */
static int display(const uint8_t* tx, size_t size) {
    assert(!s_display_failed && s_probes == 1);
    ++s_oled_ops;
    if (++s_transfers == s_fail_at) {
        s_display_failed = true;
        return -1;
    }
    if (tx[0] == 0x40) {
        assert(size == 17 && s_page < 8 && s_col <= 112);
        memcpy(s_glass[s_page] + s_col, tx + 1, 16);
        s_col += 16;
    } else if (size == 4) {
        assert(!tx[0] && tx[1] >= 0xb0 && tx[1] <= 0xb7);
        s_page = tx[1] - 0xb0;
        s_col = (tx[3] & 15U) * 16 + tx[2];
    } else if (size == 2) {
        assert(!tx[0] && tx[1] == 0xaf && !s_on);
        ++s_on;
        if (fail("drive-fault") || fail("fault")) {
            fb_frame_t expected;
            fb_view_t v = fb_panel_view(&s_view, s_now);
            fb_panel_draw(expected, &v, FB_PAGE_FAULT);
            assert(!memcmp(expected, s_glass, sizeof expected));
        }
    } else {
        assert(size == 26 && tx[1] == 0xae && s_transfers == 1);
    }
    return ESP_OK;
}

int xp_idf_i2c_transfer(const xp_idf_i2c* bus, uint8_t addr, const uint8_t* tx,
                        size_t tx_len, uint8_t* rx, size_t rx_len,
                        int timeout) {
    static uint8_t s_registers[256];
    assert(bus == &s_bus && !fail("no-bus"));
    if (addr == 0x3c) {
        assert(!rx && !rx_len && timeout == 5);
        assert(s_views == s_tick + 1);
        return display(tx, tx_len);
    }
    /* IMU traffic owns the first part of every task iteration. */
    assert(s_views == s_tick && !s_oled_ops);
    bool mpu = fail("mpu");
    if (addr != (mpu ? 0x68 : 0x6a)) {
        return -1;
    }
    if (tx_len == 2) {
        assert(!rx && !rx_len && timeout == 5);
        s_registers[tx[0]] = tx[1];
        return ESP_OK;
    }
    assert(tx_len == 1 && rx && timeout == 4);
    if (rx_len == 1) {
        if (tx[0] == (mpu ? 0x75 : 0x0f)) {
            *rx = fail("bad-id") ? 0xff : addr;
        } else {
            *rx = fail("configure") ? 0xff : s_registers[tx[0]];
        }
        return ESP_OK;
    }
    assert(tx[0] == (mpu ? 0x3b : 0x22));
    assert(rx_len == (mpu ? 14 : 12));
    ++s_imu_reads;
    memset(rx, 0, rx_len);
    rx[mpu ? 0 : 7] = 1;
    return fail("frame") && s_tick == 13;
}

int rmt_new_rx_channel(const rmt_rx_channel_config_t* config,
                       rmt_channel_handle_t* channel) {
    assert(config->gpio_num == 47 && config->mem_block_symbols == 48);
    assert(config->resolution_hz == 1000000);
    if (fail("channel")) {
        return -1;
    }
    *channel = &s_channel;
    return ESP_OK;
}

int rmt_rx_register_event_callbacks(rmt_channel_handle_t channel,
                                    const rmt_rx_event_callbacks_t* callbacks,
                                    void* arg) {
    assert(channel == &s_channel && !arg);
    s_callbacks = *callbacks;
    return fail("callback");
}

int rmt_enable(rmt_channel_handle_t channel) {
    assert(channel == &s_channel);
    ++s_enables;
    return fail("enable") || fail("delete") ||
           (s_enables > 1 && fail("reenable"));
}

int rmt_disable(rmt_channel_handle_t channel) {
    assert(channel == &s_channel);
    ++s_disables;
    s_armed = false;
    return fail("disable");
}

int rmt_del_channel(rmt_channel_handle_t channel) {
    assert(channel == &s_channel && !s_released);
    if (fail("delete")) {
        return -1;
    }
    s_released = true;
    return ESP_OK;
}

int rmt_receive(rmt_channel_handle_t channel, void* data, size_t size,
                const rmt_receive_config_t* config) {
    assert(channel == &s_channel && !s_released && !s_armed);
    assert(size == 48 * sizeof *s_buffer);
    assert(config->signal_range_min_ns == 2000 &&
           config->signal_range_max_ns == 25000000);
    ++s_receives;
    if (fail("receive") && s_receives == 2) {
        return -1;
    }
    s_buffer = data;
    s_armed = true;
    return ESP_OK;
}

/** \brief           Deliver RMT completion after trigger, before next tick. */
static void echo(void) {
    bool timeout =
        fail("timeout") || fail("disable") || fail("reenable") || fail("reset");
    if (!s_armed || (timeout && s_receives == 1) ||
        (fail("late") && s_tick % 10 != 6)) {
        return;
    }
    s_armed = false;
    s_buffer[0] =
        (rmt_symbol_word_t){.level1 = 1, .duration1 = fail("near") ? 5 : 2000};
    if (fail("noise")) {
        s_buffer[0].level0 = 1;
        s_buffer[0].duration0 = 300;
    }
    size_t count = fail("zero")       ? 0
                   : fail("full")     ? 48
                   : fail("overflow") ? 49
                                      : 1;
    rmt_rx_done_event_data_t event = {.num_symbols = count,
                                      .received_symbols = s_buffer};
    assert(s_callbacks.on_recv_done(&s_channel, &event, NULL));
}

/** \brief           Supply immutable-by-copy real-time status to the owner. */
static void read_panel(fb_panel_input_t* input) {
    assert(++s_views == s_tick + 1);
    bool fault = fail("fault") && s_tick >= 25;
    s_view = (fb_panel_input_t){
        .disabled = true,
        .boot = fail("drive-fault") ? FB_DRIVE_FAILED : FB_READY,
        .state = fault           ? FB_FAULT
                 : s_tick >= 130 ? FB_RUN
                                 : FB_IDLE,
        .reason = fault ? FB_STALLED : FB_OKAY,
        .sample_us = s_now,
        .cycle = s_tick + 1,
    };
    *input = s_view;
}

/** \brief           Check timeout and failure values before a later recovery.
 */
static void check_reading(fb_readings_t r) {
    if (fail("adc-absent") || fail("adc-floating")) {
        assert(s_adc_released && !r.supply_mv && !r.supply_ready);
    } else if (fail("adc-clip") || fail("adc-cal") || fail("adc-fail") ||
               (fail("adc-gap") && s_tick >= 37 && s_tick < 40)) {
        assert(!r.supply_mv && !r.supply_ready);
    } else if (fail("usb") || (fail("adc-drop") && s_tick == 30)) {
        assert(r.supply_mv == 4869 && !r.supply_ready);
    } else {
        bool qualifying = s_tick < 10 ||
                          (fail("adc-drop") && s_tick > 30 && s_tick < 41) ||
                          (fail("adc-gap") && s_tick >= 40 && s_tick < 50);
        assert(r.supply_mv == 11696 && r.supply_ready != qualifying);
    }
    assert(r.led_failed == (fail("led") || fail("no-led")));
    if (fail("frame") && s_tick == 13) {
        assert(r.imu_status == FB_BUS_ERROR);
    }
    if (fail("receive") && s_tick == 10) {
        assert(r.sonar_status == FB_BUS_ERROR && isnan(r.range_m));
    }
    if (fail("timeout") && s_tick == 7) {
        assert(r.sonar_status == FB_NO_ECHO && isnan(r.range_m));
    }
    if (fail("stale") && s_tick == 11) {
        uint64_t saved = s_now;
        s_now = r.imu_us + 50000;
        fb_sensors_get(&r);
        assert(r.imu_status == FB_STALE);
        s_now = r.sonar_us + 250000;
        fb_sensors_get(&r);
        assert(r.sonar_status == FB_STALE);
        s_now = saved;
    }
}

int xTaskDelayUntil(TickType_t* last, unsigned period) {
    assert(period == 10 && s_oled_ops <= 1 && s_views == s_tick + 1);
    s_oled_ops = 0;
    fb_readings_t r;
    fb_sensors_get(&r);
    check_reading(r);
    echo();
    *last += period;
    s_now += 10000;
    if (++s_tick == 150) {
        longjmp(s_done, 1);
    }
    return fail("delay") && s_tick == 8 ? pdFALSE : pdTRUE;
}

/** \brief           Verify recovery and isolation after 1.5 seconds. */
static void check_end(void) {
    fb_readings_t r;
    fb_sensors_get(&r);
    assert(s_tick == s_views && s_led_calls == (fail("no-led") ? 0 : s_tick));
    if (fail("no-bus") || fail("bad-id")) {
        assert(!s_imu_reads && r.imu_status == FB_NO_DEVICE);
    } else if (fail("configure")) {
        assert(!s_imu_reads && r.imu_status == FB_BUS_ERROR);
    } else {
        assert(r.imu_status == FB_SAMPLE_OK && r.accel[0] > 0);
        assert(r.imu_seq == s_imu_reads && r.imu_us + 10000 == s_now);
        assert(s_imu_reads == (fail("frame") ? 31U : 140U));
    }
    if (fail("no-bus") || fail("handle") || fail("probe")) {
        assert(!s_transfers && !s_on);
    } else if (s_fail_at) {
        assert(s_display_failed && s_transfers == s_fail_at && !s_on);
    } else {
        assert(s_on == 1 && s_transfers >= 74);
    }
    assert(s_probes == (unsigned)(!fail("no-bus") && !fail("handle")));
    if (fail("queue") || fail("line") || fail("direction") || fail("channel") ||
        fail("callback") || fail("enable") || fail("delete")) {
        assert(!s_receives && s_echo.live == fail("delete"));
        assert(s_released == (fail("callback") || fail("enable")));
        assert(r.sonar_status == FB_BUS_ERROR);
    } else if (fail("disable") || fail("reenable") || fail("reset") ||
               fail("high") || fail("low")) {
        assert(s_receives == 1 && r.sonar_status == FB_BUS_ERROR);
    } else {
        assert(s_receives == 15 && s_delays == (fail("receive") ? 14U : 15U));
        if (fail("noise") || fail("overflow") || fail("full") || fail("late") ||
            fail("zero")) {
            assert(r.sonar_status == FB_NO_ECHO && isnan(r.range_m));
        } else if (fail("near")) {
            assert(r.sonar_status == FB_OUT_OF_RANGE && isnan(r.range_m));
        } else {
            assert(r.sonar_status == FB_SAMPLE_OK && r.sonar_seq == 15);
            assert(fabsf(r.range_m - .343f) < .0001f);
        }
    }
    if (fail("timeout")) {
        assert(s_enables == 2 && s_disables == 1);
    }
}

/** \brief           Check startup contracts before advancing the scheduler. */
int main(int argc, char** argv) {
    assert(argc == 2 || argc == 3);
    s_case = argv[1];
    if (argc == 3) {
        s_fail_at = (unsigned)atoi(argv[2]);
    }
    fb_readings_t empty;
    fb_sensors_get(&empty);
    assert(empty.imu_status == FB_NO_DEVICE && empty.led_failed);
    assert(empty.sonar_status == FB_NO_DEVICE && isnan(empty.range_m));
    assert(!fb_sensors_start(&s_bus, &s_led, read_panel));
    if (fail("sensor-queue")) {
        assert(!fb_sensors_prepare());
    }
    assert(fb_sensors_prepare() && !fb_sensors_prepare());
    assert(!fb_sensors_start(&s_bus, &s_led, NULL));
    if (fail("task")) {
        assert(!fb_sensors_start(&s_bus, &s_led, read_panel));
        fb_sensors_release_queues();
        fb_sensors_release_queues();
        assert(!s_sensor.live && fb_sensors_prepare());
    }
    assert(fb_sensors_start(fail("no-bus") ? NULL : &s_bus,
                            fail("no-led") ? NULL : &s_led, read_panel));
    fb_sensors_release_queues();
    assert(s_sensor.live && !fb_sensors_prepare());
    assert(!fb_sensors_start(&s_bus, &s_led, read_panel));
    if (setjmp(s_done) == 0) {
        s_task(NULL);
        assert(false);
    }
    check_end();
    return 0;
}
