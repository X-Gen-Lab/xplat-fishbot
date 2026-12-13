/**
 * \file            sensors.c
 * \brief           Own I2C, echo capture and LED output on CPU0.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/rmt_rx.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "fishbot/board.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "soc/sens_reg.h"
#include <math.h>

enum {
    FB_ECHO_WORDS = 48,
    FB_ECHO_TIMEOUT_US = 70000,
    FB_TRIGGER_PERIOD_US = 100000
};

static QueueHandle_t s_values, s_echoes;
static const xp_idf_i2c* s_bus;
static const xp_idf_gpio* s_led;
static fb_panel_read_t s_read_panel;
static fb_panel_t s_oled;
static bool s_started;
static uint8_t s_address;
static fb_imu_kind_t s_kind;
static rmt_channel_handle_t s_rx;
static rmt_symbol_word_t s_buffer[FB_ECHO_WORDS];

/** \brief           Read from the current candidate or selected IMU. */
static bool read_reg(uint8_t reg, uint8_t* data, size_t n) {
    return xp_idf_i2c_transfer(s_bus, s_address, &reg, 1, data, n, 4) == ESP_OK;
}

/** \brief           Verify effective settings before reporting any sample. */
static bool configure(uint8_t reg, uint8_t value) {
    uint8_t pair[] = {reg, value}, check;
    return xp_idf_i2c_transfer(s_bus, s_address, pair, 2, NULL, 0, 5) ==
               ESP_OK &&
           read_reg(reg, &check, 1) && check == value;
}

/** \brief           Separate an absent identity from a failed configuration. */
static fb_imu_kind_t detect(uint8_t* status) {
    *status = FB_NO_DEVICE;
    if (!s_bus) {
        return FB_UNKNOWN_IMU;
    }
    for (s_address = 0x68; s_address <= 0x6b; ++s_address) {
        uint8_t id;
        bool mpu = s_address <= 0x69;
        if (!read_reg(mpu ? 0x75 : 0x0f, &id, 1) || id != (mpu ? 0x68 : 0x6a)) {
            continue;
        }
        bool configured = mpu ? configure(0x6b, 1) && configure(0x1a, 3) &&
                                    configure(0x19, 9) && configure(0x1b, 0) &&
                                    configure(0x1c, 0)
                              : configure(0x12, 0x44) &&
                                    configure(0x10, 0x40) &&
                                    configure(0x11, 0x40);
        if (configured) {
            *status = FB_NOT_READY;
            return mpu ? FB_MPU6050 : FB_LSM6DS3TR_C;
        }
        *status = FB_BUS_ERROR;
    }
    return FB_UNKNOWN_IMU;
}

/** \brief           Schedule IMU traffic before display writes. */
static void imu_poll(fb_readings_t* r, uint64_t now) {
    static uint64_t s_retry, s_ready;
    if (s_kind == FB_UNKNOWN_IMU && now >= s_retry) {
        s_kind = detect(&r->imu_status);
        s_ready = esp_timer_get_time() + 100000;
        s_retry = now + 1000000;
    }
    if (s_kind == FB_UNKNOWN_IMU || now < s_ready) {
        return;
    }
    uint8_t frame[14];
    unsigned len = s_kind == FB_MPU6050 ? 14 : 12;
    uint8_t reg = s_kind == FB_MPU6050 ? 0x3b : 0x22;
    r->imu_us = esp_timer_get_time();
    ++r->imu_seq;
    if (read_reg(reg, frame, len) && fb_six_axis(s_kind, frame, len, r)) {
        r->imu_status = FB_SAMPLE_OK;
    } else {
        r->imu_status = FB_BUS_ERROR;
        s_kind = FB_UNKNOWN_IMU;
        s_retry = r->imu_us + 1000000;
    }
}

/** \brief           Hand off a completed buffer before the next receive. */
static bool echo_done(rmt_channel_handle_t channel,
                      const rmt_rx_done_event_data_t* event, void* ctx) {
    (void)channel;
    (void)ctx;
    BaseType_t wake = pdFALSE;
    size_t n = event->num_symbols;
    xQueueOverwriteFromISR(s_echoes, &n, &wake);
    return wake == pdTRUE;
}

/** \brief           Retain the ISR queue if the channel cannot be deleted. */
static void sonar_release(void) {
    if (s_rx && rmt_del_channel(s_rx) == ESP_OK) {
        s_rx = NULL;
    }
    if (!s_rx && s_echoes) {
        vQueueDelete(s_echoes);
        s_echoes = NULL;
    }
}

/** \brief           Configure a single 1 MHz RMT receiver for the echo. */
static bool sonar_open(void) {
    rmt_rx_channel_config_t cfg = {.gpio_num = ECHO_PIN,
                                   .clk_src = RMT_CLK_SRC_DEFAULT,
                                   .resolution_hz = 1000000,
                                   .mem_block_symbols = FB_ECHO_WORDS};
    rmt_rx_event_callbacks_t cb = {.on_recv_done = echo_done};
    s_echoes = xQueueCreate(1, sizeof(size_t));
    if (s_echoes && gpio_set_level(TRIG_PIN, 0) == ESP_OK &&
        gpio_set_direction(TRIG_PIN, GPIO_MODE_OUTPUT) == ESP_OK &&
        rmt_new_rx_channel(&cfg, &s_rx) == ESP_OK &&
        rmt_rx_register_event_callbacks(s_rx, &cb, NULL) == ESP_OK &&
        rmt_enable(s_rx) == ESP_OK) {
        return true;
    }
    sonar_release();
    return false;
}

/** \brief           Reject saturated buffers and ambiguous pulse trains. */
static uint32_t echo_width(size_t n) {
    uint32_t width = 0;
    unsigned highs = 0;
    if (n >= FB_ECHO_WORDS) {
        return 0;
    }
    for (size_t i = 0; i < n; ++i) {
        if (s_buffer[i].level0 && s_buffer[i].duration0) {
            width = s_buffer[i].duration0;
            ++highs;
        }
        if (s_buffer[i].level1 && s_buffer[i].duration1) {
            width = s_buffer[i].duration1;
            ++highs;
        }
    }
    return highs == 1 ? width : 0;
}

/** \brief           Only reuse the buffer after stopping the old transfer. */
static bool reset_receiver(bool restart) {
    if (rmt_disable(s_rx) != ESP_OK) {
        return false;
    }
    if (restart && xQueueReset(s_echoes) == pdPASS &&
        rmt_enable(s_rx) == ESP_OK) {
        return true;
    }
    sonar_release();
    return false;
}

/** \brief           Poll without waiting. False retires the receiver. */
static bool sonar_poll(fb_readings_t* r, uint64_t now) {
    static uint64_t s_next, s_triggered;
    static bool s_pending;
    if (s_pending) {
        size_t n = 0;
        bool received = xQueueReceive(s_echoes, &n, 0) == pdTRUE;
        bool late = now - s_triggered >= FB_ECHO_TIMEOUT_US;
        if (!received && !late) {
            return true;
        }
        s_pending = false;
        r->sonar_us = s_triggered;
        ++r->sonar_seq;
        r->sonar_status = fb_echo_range(late ? 0 : echo_width(n), &r->range_m);
        if (!received && !reset_receiver(true)) {
            r->sonar_status = FB_BUS_ERROR;
            return false;
        }
    }
    if (now < s_next) {
        return true;
    }
    rmt_receive_config_t config = {.signal_range_min_ns = 2000,
                                   .signal_range_max_ns = 25000000};
    s_next = now + FB_TRIGGER_PERIOD_US;
    bool armed =
        rmt_receive(s_rx, s_buffer, sizeof s_buffer, &config) == ESP_OK;
    if (armed) {
        bool high = gpio_set_level(TRIG_PIN, 1) == ESP_OK;
        esp_rom_delay_us(12);
        if (gpio_set_level(TRIG_PIN, 0) == ESP_OK && high) {
            s_triggered = now;
            s_pending = true;
            return true;
        }
        /* A trigger fault ends further requests, even on successful cleanup. */
        (void)reset_receiver(false);
    }
    r->sonar_status = FB_BUS_ERROR;
    r->range_m = NAN;
    r->sonar_us = now;
    ++r->sonar_seq;
    return !armed;
}

/** \brief           One synchronous block borrowed only for this call. */
static bool oled_tx(const uint8_t* bytes, unsigned count) {
    return xp_idf_i2c_transfer(s_bus, FB_PANEL_ADDR, bytes, count, NULL, 0,
                               5) == ESP_OK;
}

/** \brief           Probe the one declared address on the already owned bus. */
static bool probe(void) {
    i2c_master_bus_handle_t hw = NULL;
    return s_bus && i2c_master_get_bus_handle(s_bus->selector, &hw) == ESP_OK &&
           hw && i2c_master_probe(hw, FB_PANEL_ADDR, 5) == ESP_OK;
}

/** \brief           Probe, initialize, or advance once per sensing tick. */
static void display_poll(const fb_panel_input_t* input) {
    static bool s_probe = true, s_init;
    static unsigned s_peak_us;
    if (s_probe) {
        s_probe = false;
        s_init = probe();
        return;
    }
    if (s_init) {
        s_init = false;
        if (!fb_panel_begin(&s_oled, oled_tx)) {
            ESP_LOGW("panel", "init failed");
        }
        return;
    }
    if (!s_oled.active) {
        return;
    }
    uint64_t before = esp_timer_get_time();
    if (fb_panel_update(&s_oled, input, before)) {
        unsigned cost = (unsigned)(esp_timer_get_time() - before);
        if (cost > s_peak_us) {
            s_peak_us = cost;
        }
    }
    unsigned prior = s_oled.frames;
    if (!fb_panel_step(&s_oled, oled_tx)) {
        ESP_LOGW("panel", "write failed");
    }
    if (s_oled.frames != prior &&
        (s_oled.frames == 1 || s_oled.frames % 100 == 0)) {
        ESP_LOGI("panel", "frames=%u tx=%u render_max_us=%u stack=%u",
                 s_oled.frames, s_oled.transfers, s_peak_us,
                 (unsigned)uxTaskGetStackHighWaterMark(NULL));
    }
}

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cal;
static adc_channel_t s_channel;

/** \brief           The sensing task owns this ADC unit for its lifetime. */
static bool supply_open(void) {
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(SUPPLY_PIN, &unit, &s_channel) != ESP_OK)
        return false;
    adc_oneshot_unit_init_cfg_t init = {.unit_id = unit};
    if (adc_oneshot_new_unit(&init, &s_adc) != ESP_OK)
        return false;
    adc_oneshot_chan_cfg_t config = {.atten = ADC_ATTEN_DB_12,
                                     .bitwidth = ADC_BITWIDTH_DEFAULT};
    adc_cali_curve_fitting_config_t cal = {.unit_id = unit,
                                           .chan = s_channel,
                                           .atten = config.atten,
                                           .bitwidth = config.bitwidth};
    /* On S3 the oneshot HAL polls SENS for completion with no timeout.
     * Probe the block after power acquisition, before any conversion. */
    uint32_t date = REG_GET_FIELD(SENS_SARDATE_REG, SENS_SAR_DATE);
    if (!date || date == SENS_SAR_DATE_V ||
        adc_oneshot_config_channel(s_adc, s_channel, &config) != ESP_OK ||
        adc_cali_create_scheme_curve_fitting(&cal, &s_cal) != ESP_OK) {
        if (adc_oneshot_del_unit(s_adc) != ESP_OK)
            ESP_LOGW("supply", "ADC release failed");
        return false;
    }
    return true;
}

/** \brief           Reject isolated spikes. Radio timeouts never renew age. */
static void supply_poll(fb_readings_t* r) {
    static uint64_t s_since;
    int sum = 0, lo = 4096, hi = 0;
    uint64_t now = esp_timer_get_time();
    for (int i = 0; i < 3; ++i) {
        int raw, mv;
        if (adc_oneshot_read(s_adc, s_channel, &raw) != ESP_OK || raw < 0 ||
            raw >= 4095 || adc_cali_raw_to_voltage(s_cal, raw, &mv) != ESP_OK ||
            mv < 0 || mv > 3200)
            return;
        lo = mv < lo ? mv : lo;
        hi = mv > hi ? mv : hi;
        sum += mv;
    }
    /* Reference divider 5.02. Require 100 ms of stable external power.
     * Drop qualification on the first low median or a sampling gap. */
    r->supply_mv = (uint32_t)(sum - lo - hi) * 502u / 100u;
    if (!r->supply_us || now < r->supply_us ||
        now - r->supply_us >= FB_SUPPLY_STALE_US)
        s_since = 0;
    r->supply_us = now;
    if (r->supply_mv < FB_SUPPLY_MIN_MV)
        s_since = 0;
    else if (!s_since)
        s_since = now;
    r->supply_ready = s_since && now - s_since >= 100000;
}

/** \brief           Only this task schedules the shared I2C bus at runtime. */
static void sense_task(void* ctx) {
    (void)ctx;
    fb_panel_input_t input = {0};
    fb_readings_t r = {.imu_status = FB_NO_DEVICE, .range_m = NAN};
    bool supply = supply_open();
    if (!supply)
        ESP_LOGW("supply", "ADC unavailable");
    bool sonar = sonar_open();
    r.sonar_status = sonar ? FB_NOT_READY : FB_BUS_ERROR;
    TickType_t tick = xTaskGetTickCount();
    for (;;) {
        uint64_t now = esp_timer_get_time();
        imu_poll(&r, now);
        if (sonar) {
            sonar = sonar_poll(&r, esp_timer_get_time());
        }
        if (supply)
            supply_poll(&r);
        s_read_panel(&input);
        int high = input.state == FB_RUN ||
                   (now / (input.state == FB_FAULT ? 100000 : 500000)) % 2;
        r.led_failed = !s_led || xp_idf_gpio_write(s_led, high) != ESP_OK;
        xQueueOverwrite(s_values, &r);
        input.sensors = r;
        display_poll(&input);
        if (!xTaskDelayUntil(&tick, pdMS_TO_TICKS(10))) {
            tick = xTaskGetTickCount();
        }
    }
}

void fb_sensors_release_queues(void) {
    if (!s_started && s_values) {
        vQueueDelete(s_values);
        s_values = NULL;
    }
}

bool fb_sensors_prepare(void) {
    if (s_values || s_started) {
        return false;
    }
    s_values = xQueueCreate(1, sizeof(fb_readings_t));
    return s_values != NULL;
}

bool fb_sensors_start(const xp_idf_i2c* imu, const xp_idf_gpio* light,
                      fb_panel_read_t read) {
    if (!s_values || !read || s_started) {
        return false;
    }
    s_bus = imu;
    s_led = light;
    s_read_panel = read;
    s_started = xTaskCreatePinnedToCore(sense_task, "sensors", 5120, NULL, 4,
                                        NULL, 0) == pdPASS;
    if (!s_started) {
        s_bus = NULL;
        s_led = NULL;
        s_read_panel = NULL;
    }
    return s_started;
}

void fb_sensors_get(fb_readings_t* out) {
    if (!s_values || !xQueuePeek(s_values, out, 0)) {
        *out = (fb_readings_t){.imu_status = FB_NO_DEVICE,
                               .sonar_status = FB_NO_DEVICE,
                               .range_m = NAN,
                               .led_failed = true};
        return;
    }
    uint64_t now = esp_timer_get_time();
    if (!out->supply_us || now < out->supply_us ||
        now - out->supply_us >= FB_SUPPLY_STALE_US) {
        out->supply_mv = 0;
        out->supply_ready = false;
    }
    out->imu_status =
        fb_sample_status(out->imu_status, out->imu_us, now, 50000);
    out->sonar_status =
        fb_sample_status(out->sonar_status, out->sonar_us, now, 250000);
}
