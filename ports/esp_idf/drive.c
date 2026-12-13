/**
 * \file            drive.c
 * \brief           Own PCNT and MCPWM for four motor connectors.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/drive.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
#include <math.h>
#include <string.h>
#if SOC_MCPWM_GROUPS < 2 || SOC_MCPWM_OPERATORS_PER_GROUP < 2 ||               \
    SOC_PCNT_UNITS_PER_GROUP < 4
#error Insufficient hardware resources
#endif

enum { FB_PWM_PERIOD = FB_DUTY_TICKS, FB_LIMIT = 30000 };
typedef struct {
    pcnt_unit_handle_t unit;
    pcnt_channel_handle_t input[2];
    mcpwm_oper_handle_t op;
    mcpwm_cmpr_handle_t compare;
    mcpwm_gen_handle_t gen[2];
    bool enabled, running;
} fb_wheel_t;
typedef struct {
    mcpwm_timer_handle_t timer;
    unsigned drain_us;
    bool enabled, running;
} fb_group_t;
static fb_wheel_t s_wheels[4];
static fb_group_t s_groups[2];
static bool s_live, s_isolated;

/** \brief           Try both generator outputs even if the first fails. */
static bool low(fb_wheel_t* w) {
    bool ok = true;
    for (int j = 0; j < 2; ++j)
        if (w->gen[j] &&
            mcpwm_generator_set_force_level(w->gen[j], 0, true) != ESP_OK)
            ok = false;
    return ok;
}

bool fb_drive_off(void* ctx) {
    (void)ctx;
    bool ok = true;
    for (int i = 0; i < 4; ++i)
        if (!low(&s_wheels[i]))
            ok = false;
    return ok;
}

bool fb_drive_write(void* ctx, unsigned wheel, double duty) {
    unsigned i = wheel;
    (void)ctx;
    if (!s_live || s_isolated || i >= 4 || !isfinite(duty) || fabs(duty) > 1.0)
        return false;
    fb_wheel_t* w = &s_wheels[i];
    int dir = duty < 0;
    /* UP counts 0 through period-1. The SDK accepts compare == period:
     * no falling compare event at full scale. Never force a pin high. */
    unsigned ticks = (unsigned)(fabs(duty) * FB_PWM_PERIOD);
    if (!ticks)
        return low(w);
    return mcpwm_generator_set_force_level(w->gen[1 - dir], 0, true) ==
               ESP_OK &&
           mcpwm_comparator_set_compare_value(w->compare, ticks) == ESP_OK &&
           mcpwm_generator_set_force_level(w->gen[dir], -1, true) == ESP_OK;
}

#define FB_CHECK(call)                                                         \
    do {                                                                       \
        if ((call) != ESP_OK)                                                  \
            goto fail;                                                         \
    } while (0)

/** \brief           Bind one counter, operator and pair of generators. */
static bool open_wheel(int i) {
    fb_wheel_t* w = &s_wheels[i];
    pcnt_unit_config_t config = {.high_limit = FB_LIMIT,
                                 .low_limit = -FB_LIMIT,
                                 .flags.accum_count = true};
    FB_CHECK(pcnt_new_unit(&config, &w->unit));
    FB_CHECK(pcnt_unit_add_watch_point(w->unit, FB_LIMIT));
    FB_CHECK(pcnt_unit_add_watch_point(w->unit, -FB_LIMIT));
    pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    FB_CHECK(pcnt_unit_set_glitch_filter(w->unit, &filter));
    for (int j = 0; j < 2; ++j) {
        pcnt_chan_config_t ch = {.edge_gpio_num = motor_pins[i][2 + j],
                                 .level_gpio_num = motor_pins[i][3 - j]};
        FB_CHECK(pcnt_new_channel(w->unit, &ch, &w->input[j]));
        FB_CHECK(pcnt_channel_set_edge_action(
            w->input[j],
            j ? PCNT_CHANNEL_EDGE_ACTION_DECREASE
              : PCNT_CHANNEL_EDGE_ACTION_INCREASE,
            j ? PCNT_CHANNEL_EDGE_ACTION_INCREASE
              : PCNT_CHANNEL_EDGE_ACTION_DECREASE));
        FB_CHECK(pcnt_channel_set_level_action(
            w->input[j], PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP));
    }
    FB_CHECK(pcnt_unit_enable(w->unit));
    w->enabled = true;
    FB_CHECK(pcnt_unit_clear_count(w->unit));
    FB_CHECK(pcnt_unit_start(w->unit));
    w->running = true;

    mcpwm_operator_config_t op = {.group_id = i / 2};
    FB_CHECK(mcpwm_new_operator(&op, &w->op));
    FB_CHECK(mcpwm_operator_connect_timer(w->op, s_groups[i / 2].timer));
    mcpwm_comparator_config_t cmp = {.flags.update_cmp_on_tez = true};
    FB_CHECK(mcpwm_new_comparator(w->op, &cmp, &w->compare));
    FB_CHECK(mcpwm_comparator_set_compare_value(w->compare, 1));
    for (int j = 0; j < 2; ++j) {
        mcpwm_generator_config_t gen = {.gen_gpio_num = motor_pins[i][j]};
        FB_CHECK(mcpwm_new_generator(w->op, &gen, &w->gen[j]));
        FB_CHECK(mcpwm_generator_set_force_level(w->gen[j], 0, true));
        FB_CHECK(mcpwm_generator_set_action_on_timer_event(
            w->gen[j], MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                    MCPWM_TIMER_EVENT_EMPTY,
                                                    MCPWM_GEN_ACTION_HIGH)));
        FB_CHECK(mcpwm_generator_set_action_on_compare_event(
            w->gen[j],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, w->compare,
                                           MCPWM_GEN_ACTION_LOW)));
    }
    return true;
fail:
    return false;
}

/** \brief           Set all physical driver inputs to idle. */
static bool all_low(void) {
    bool ok = true;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 2; ++j) {
            int pin = motor_pins[i][j];
            if (gpio_set_level(pin, 0) != ESP_OK ||
                gpio_set_direction(pin, GPIO_MODE_OUTPUT) != ESP_OK)
                ok = false;
        }
    return ok;
}

/** \brief           Keep the same comparator quantum at both carriers. */
static bool open_at(unsigned hz) {
    if (s_live || s_isolated)
        return false;
    if (!all_low())
        goto fail;
    for (int i = 0; i < 2; ++i) {
        mcpwm_timer_config_t t = {.group_id = i,
                                  .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
                                  .resolution_hz = FB_PWM_PERIOD * hz,
                                  .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
                                  .period_ticks = FB_PWM_PERIOD};
        s_groups[i].drain_us = 2000000u / hz;
        FB_CHECK(mcpwm_new_timer(&t, &s_groups[i].timer));
    }
    for (int i = 0; i < 4; ++i)
        if (!open_wheel(i))
            goto fail;
    if (!fb_drive_off(NULL))
        goto fail;
    for (int i = 0; i < 2; ++i) {
        FB_CHECK(mcpwm_timer_enable(s_groups[i].timer));
        s_groups[i].enabled = true;
        FB_CHECK(mcpwm_timer_start_stop(s_groups[i].timer,
                                        MCPWM_TIMER_START_NO_STOP));
        s_groups[i].running = true;
    }
    s_live = true;
    /* Confirm that every PCNT handle is readable with both inputs forced low.
     * Discard these boot counts. Periodic sampling establishes its own
     * baseline. */
    fb_feedback_t probe = {0};
    fb_drive_sample(&probe);
    if (probe.valid != 15)
        goto fail;
    return true;
fail:
    (void)fb_drive_close();
    return false;
}

bool fb_drive_open(void) {
    return open_at(20000);
}

bool fb_drive_open_mobile(void) {
    return open_at(1000);
}

bool fb_drive_close(void) {
    s_live = false;
    s_isolated = true;
    /* On a failed release keep the remaining ownership and prevent reopening.
     */
    if (!fb_drive_off(NULL))
        return false;
    for (int i = 1; i >= 0; --i) {
        fb_group_t* g = &s_groups[i];
        if (g->running) {
            FB_CHECK(mcpwm_timer_start_stop(g->timer, MCPWM_TIMER_STOP_EMPTY));
            /* Allow two periods to reach EMPTY after forcing both pins low. */
            esp_rom_delay_us(g->drain_us);
            g->running = false;
        }
        if (g->enabled) {
            FB_CHECK(mcpwm_timer_disable(g->timer));
            g->enabled = false;
        }
    }
    for (int i = 3; i >= 0; --i) {
        fb_wheel_t* w = &s_wheels[i];
        for (int j = 1; j >= 0; --j) {
            if (w->gen[j])
                FB_CHECK(mcpwm_del_generator(w->gen[j]));
            w->gen[j] = NULL;
        }
        if (w->compare)
            FB_CHECK(mcpwm_del_comparator(w->compare));
        w->compare = NULL;
        if (w->op)
            FB_CHECK(mcpwm_del_operator(w->op));
        w->op = NULL;
        if (w->running)
            FB_CHECK(pcnt_unit_stop(w->unit));
        w->running = false;
        if (w->enabled)
            FB_CHECK(pcnt_unit_disable(w->unit));
        w->enabled = false;
        for (int j = 1; j >= 0; --j) {
            if (w->input[j])
                FB_CHECK(pcnt_del_channel(w->input[j]));
            w->input[j] = NULL;
        }
        if (w->unit)
            FB_CHECK(pcnt_del_unit(w->unit));
        w->unit = NULL;
    }
    for (int i = 1; i >= 0; --i) {
        if (s_groups[i].timer)
            FB_CHECK(mcpwm_del_timer(s_groups[i].timer));
        s_groups[i].timer = NULL;
    }
    if (!all_low())
        return false;
    s_isolated = false;
    return true;
fail:
    return false;
}

void fb_drive_sample(fb_feedback_t* s) {
    s->start = esp_timer_get_time();
    s->valid = 0;
    if (s_live && !s_isolated)
        for (int i = 0; i < 4; ++i) {
            int count = 0;
            if (pcnt_unit_get_count(s_wheels[i].unit, &count) == ESP_OK) {
                s->count[i] = (uint32_t)count;
                s->valid |= 1u << i;
            }
        }
    s->end = esp_timer_get_time();
}
