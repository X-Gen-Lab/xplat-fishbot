/**
 * \file            mock_idf.h
 * \brief           Model the SDK calls used by the drive port.
 * \author          FishBot maintainers
 */

#ifndef MOCK_IDF_H
#define MOCK_IDF_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
enum {
    ESP_OK = 0,
    GPIO_MODE_OUTPUT,
    PCNT_CHANNEL_EDGE_ACTION_INCREASE,
    PCNT_CHANNEL_EDGE_ACTION_DECREASE,
    PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
    PCNT_CHANNEL_LEVEL_ACTION_KEEP,
    MCPWM_TIMER_CLK_SRC_DEFAULT,
    MCPWM_TIMER_COUNT_MODE_UP,
    MCPWM_TIMER_START_NO_STOP,
    MCPWM_TIMER_STOP_EMPTY
};
typedef int *pcnt_unit_handle_t, *pcnt_channel_handle_t, *mcpwm_oper_handle_t;
typedef int *mcpwm_cmpr_handle_t, *mcpwm_gen_handle_t, *mcpwm_timer_handle_t;
typedef struct {
    int high_limit, low_limit;
    struct {
        bool accum_count;
    } flags;
} pcnt_unit_config_t;
typedef struct {
    int max_glitch_ns;
} pcnt_glitch_filter_config_t;
typedef struct {
    int edge_gpio_num, level_gpio_num;
} pcnt_chan_config_t;
typedef struct {
    int group_id;
} mcpwm_operator_config_t;
typedef struct {
    struct {
        bool update_cmp_on_tez;
    } flags;
} mcpwm_comparator_config_t;
typedef struct {
    int gen_gpio_num;
} mcpwm_generator_config_t;
typedef struct {
    int group_id, clk_src, resolution_hz, count_mode, period_ticks;
} mcpwm_timer_config_t;
int allocate(const void*, int**);
int release(int*);
int operation(int*, ...);
int mock_pin(int, int);
int mock_compare(int*, unsigned);
int mock_level(int*, int, bool);
int read_count(int*, int*);
int64_t esp_timer_get_time(void);
#define esp_rom_delay_us(n)                         ((void)(n))
#define MCPWM_GEN_TIMER_EVENT_ACTION(a, b, c)       1
#define MCPWM_GEN_COMPARE_EVENT_ACTION(a, b, c)     2
#define pcnt_new_unit                               allocate
#define pcnt_new_channel(parent, config, out)       allocate(config, out)
#define pcnt_del_unit                               release
#define pcnt_del_channel                            release
#define mcpwm_new_operator                          allocate
#define mcpwm_new_timer                             allocate
#define mcpwm_new_comparator(parent, config, out)   allocate(config, out)
#define mcpwm_new_generator(parent, config, out)    allocate(config, out)
#define mcpwm_del_timer                             release
#define mcpwm_del_operator                          release
#define mcpwm_del_comparator                        release
#define mcpwm_del_generator                         release
#define pcnt_unit_get_count                         read_count
#define pcnt_unit_set_glitch_filter                 operation
#define pcnt_unit_add_watch_point                   operation
#define pcnt_channel_set_edge_action                operation
#define pcnt_channel_set_level_action               operation
#define pcnt_unit_enable                            operation
#define pcnt_unit_clear_count                       operation
#define pcnt_unit_start                             operation
#define pcnt_unit_stop                              operation
#define pcnt_unit_disable                           operation
#define mcpwm_generator_set_force_level             mock_level
#define mcpwm_generator_set_action_on_timer_event   operation
#define mcpwm_generator_set_action_on_compare_event operation
#define mcpwm_comparator_set_compare_value          mock_compare
#define mcpwm_operator_connect_timer                operation
#define mcpwm_timer_enable                          operation
#define mcpwm_timer_start_stop                      operation
#define mcpwm_timer_disable                         operation
#define gpio_set_level                              mock_pin
#define gpio_set_direction                          mock_pin
#endif
