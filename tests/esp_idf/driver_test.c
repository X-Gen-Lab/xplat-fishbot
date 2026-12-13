/**
 * \file            driver_test.c
 * \brief           Inject each driver acquisition and release failure.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/drive.h"
#include "mock_idf.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static int s_handles[40], s_count, s_calls, s_fail;
static unsigned s_ticks, s_delays, s_hz = 20000;
static int* s_active;

/** \brief           Fail one selected SDK call. */
static int test(void) {
    return ++s_calls == s_fail;
}
int mock_pin(int gpio, int level) {
    assert(gpio > 0 && level >= 0);
    return test();
}
void esp_rom_delay_us(unsigned us) {
    assert(us == 2000000u / s_hz);
    ++s_delays;
}
int mcpwm_new_timer(const mcpwm_timer_config_t* cfg, int** out) {
    assert(cfg->period_ticks == 500);
    assert((unsigned)cfg->resolution_hz == s_hz * 500);
    return allocate(cfg, out);
}
int allocate(const void* cfg, int** out) {
    assert(cfg && out && !*out && s_count < 40);
    if (test())
        return 1;
    *out = &s_handles[s_count++];
    **out = 1;
    return 0;
}
int release(int* h) {
    assert(s_count && h == &s_handles[s_count - 1] && *h);
    if (test())
        return 1;
    --s_count;
    *h = 0;
    return 0;
}
int operation(int* h, ...) {
    assert(h && *h);
    return test();
}
int mock_compare(int* h, unsigned ticks) {
    assert(ticks > 0 && ticks <= 500);
    s_ticks = ticks;
    return operation(h);
}
int mock_level(int* h, int level, bool hold) {
    assert(hold && (level == 0 || level == -1));
    if (level == -1)
        s_active = h;
    else if (h == s_active)
        s_active = NULL;
    return operation(h);
}
int read_count(int* h, int* n) {
    *n = -3;
    return operation(h);
}
int64_t esp_timer_get_time(void) {
    return 10000;
}

/** \brief           Inject each driver acquisition and release failure. */
int main(void) {
    assert(fb_drive_open() && s_count == 30 && !fb_drive_open());
    int init_calls = s_calls;
    for (int pct = 1; pct <= 100; ++pct) {
        assert(fb_drive_write(NULL, 0, pct / 100.0) && s_active);
        assert(s_ticks == (unsigned)pct * 5);
    }
    int* positive = s_active;
    assert(fb_drive_off(NULL) && !s_active);
    assert(fb_drive_write(NULL, 0, -1) && s_ticks == 500);
    assert(s_active && s_active != positive);
    assert(fb_drive_write(NULL, 0, -.15) && s_ticks == 75);
    assert(fb_drive_write(NULL, 0, 0) && !s_active);
    assert(!fb_drive_write(NULL, 0, 1.001) && !s_active);
    assert(!fb_drive_write(NULL, 0, -1.001) && !s_active);
    puts("PASS MCPWM compare 1..100 percent, both endpoints, off");
    assert(fb_drive_write(NULL, 0, .2) && fb_drive_write(NULL, 2, -.5));
    assert(!fb_drive_write(NULL, 4, 0) && !fb_drive_write(NULL, 1, NAN));
    fb_feedback_t s = {0};
    fb_drive_sample(&s);
    assert(s.valid == 15 && s.count[2] == UINT32_MAX - 2);
    s_fail = s_calls + 3;
    fb_drive_sample(&s);
    assert(s.valid == 11);
    s_calls = 0;
    s_fail = 0;
    assert(fb_drive_close() && !s_count);
    int close_calls = s_calls;
    assert(s_delays == 2);
    s_hz = 1000;
    assert(fb_drive_open_mobile() && !fb_drive_open());
    assert(fb_drive_write(NULL, 0, .5) && s_ticks == 250);
    assert(fb_drive_write(NULL, 1, -.502) && s_ticks == 251);
    assert(fb_drive_close() && !s_count);
    assert(s_delays == 4);
    s_hz = 20000;
    for (int n = 1; n <= init_calls; ++n) {
        s_calls = 0;
        s_fail = n;
        assert(!fb_drive_open() && !s_count && !fb_drive_write(NULL, 0, .1));
        assert(fb_drive_open() && fb_drive_close() && !s_count);
    }
    for (int n = 1; n <= close_calls; ++n) {
        s_fail = 0;
        assert(fb_drive_open());
        s_calls = 0;
        s_fail = n;
        assert(!fb_drive_close() && !fb_drive_open());
        assert(!fb_drive_write(NULL, 0, .1) && fb_drive_close() && !s_count);
    }
    printf("PASS T04 actual drive.c with IDF mocks, %d init and %d cleanup "
           "failures, 30 handles\n",
           init_calls, close_calls);
    return 0;
}
