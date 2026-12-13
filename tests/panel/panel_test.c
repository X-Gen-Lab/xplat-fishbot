/**
 * \file            panel_test.c
 * \brief           Verify bus accounting and the actual display shadow.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/panel.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static unsigned s_calls, s_fail, s_on, s_page, s_col, s_bytes;
static fb_frame_t s_memory;

/** \brief           Model page addressing and one failed transaction. */
static bool write_i2c(const uint8_t* b, unsigned n) {
    ++s_calls;
    s_bytes += n + 1;
    if (s_calls == s_fail)
        return false;
    if (b[0] == 0x40) {
        assert(n == 17 && s_page < 8 && s_col <= 112);
        memcpy(s_memory[s_page] + s_col, b + 1, 16);
        s_col += 16;
    } else if (n == 4) {
        assert(b[0] == 0 && b[1] >= 0xb0 && b[1] <= 0xb7 && b[2] == 0);
        assert(b[3] >= 0x10 && b[3] <= 0x17);
        if (!s_on)
            assert(b[3] == 0x10);
        s_page = b[1] - 0xb0;
        s_col = (b[3] & 15u) * 16;
    } else if (n == 2) {
        assert(b[0] == 0 && b[1] == 0xaf && s_page == 7 && s_col == 128);
        ++s_on;
    } else
        assert(n == 26 && b[0] == 0 && b[1] == 0xae);
    return true;
}

/** \brief           Run one cycle and verify inactive PI state. */
static void step(fb_panel_t* p) {
    unsigned prior = s_calls;
    fb_panel_step(p, write_i2c);
    assert(s_calls - prior <= 1 && s_calls == p->transfers);
    for (int page = 0; page < 8; page++)
        for (int b = 0; b < 8; b++)
            if (p->known[page] & (1u << b))
                assert(!memcmp(p->sent[page] + 16 * b, s_memory[page] + 16 * b,
                               16));
}

/** \brief           Finish a frame within the fragmented transfer limit. */
static void drain(fb_panel_t* p) {
    for (unsigned n = 0; n < 130 && p->busy; ++n)
        step(p);
    assert(!p->busy);
    if (p->active)
        assert(!memcmp(p->image, s_memory, sizeof s_memory));
}

/** \brief           Advance a fresh snapshot to the selected layout. */
static void show(fb_panel_t* p, fb_panel_input_t* i, uint64_t now,
                 fb_page_t page) {
    i->sample_us = i->sensors.imu_us = i->sensors.sonar_us = now;
    assert(fb_panel_update(p, i, now) && p->target == page);
    drain(p);
}

/** \brief           Verify initial blanking and sparse column updates. */
static void first_frame(fb_panel_t* p, fb_panel_input_t* i) {
    for (s_fail = 1; s_fail <= 74; ++s_fail) {
        s_calls = s_on = 0;
        if (fb_panel_begin(p, write_i2c))
            show(p, i, 1, FB_PAGE_BOOT);
        assert(!p->active && !p->frames && !s_on && s_calls == s_fail);
        assert(!fb_panel_update(p, i, 200000));
        assert(!fb_panel_step(p, write_i2c) && s_calls == s_fail);
    }
    s_bytes = s_fail = s_calls = s_on = 0;
    assert(fb_panel_begin(p, write_i2c));
    show(p, i, 1000000, FB_PAGE_BOOT);
    assert(p->frames == 1 && s_on == 1 && s_calls == 74);
    assert(s_bytes == 27 + 8 * 5 + 64 * 18 + 3);
    printf("PASS OLED 74 fail points, cold frame %u wire bytes\n", s_bytes);
    memset(p->image[5], 0xff, 128);
    p->page = p->col = 0;
    p->busy = true;
    drain(p);
    assert(s_on == 1 && s_calls == 83);
    show(p, i, 1200000, FB_PAGE_DASH);
    unsigned prior = s_calls;
    show(p, i, 1350000, FB_PAGE_DASH);
    assert(s_calls == prior);
    assert(!fb_panel_update(p, i, 1350010));
    p->image[3][65] ^= 4;
    p->image[3][97] ^= 8;
    p->page = p->col = 0;
    p->busy = true;
    drain(p);
    assert(s_calls == prior + 4 && s_col == 112 && s_page == 3);
}

/** \brief           Interrupt active transfers with higher priority views. */
static void navigation(fb_panel_t* p, fb_panel_input_t* i) {
    for (int k = 0; k <= FB_NOT_READY; ++k) {
        i->sensors.imu_status = i->sensors.sonar_status = k;
        show(p, i, 1600000 + k * 200000, FB_PAGE_DASH);
        assert(p->active && s_on == 1);
    }
    show(p, i, 11000000, FB_PAGE_WHEELS);
    show(p, i, 16000000, FB_PAGE_SENSORS);
    show(p, i, 26000000, FB_PAGE_ODOM);
    show(p, i, 31000000, FB_PAGE_LINK);
    show(p, i, 36000000, FB_PAGE_SYSTEM);
    i->state = FB_RUN;
    i->disabled = false;
    i->permitted = true;
    show(p, i, 36000001, FB_PAGE_DASH);
    show(p, i, 56000001, FB_PAGE_DASH);
    i->link.state = FB_LINK_DISCONNECTED;
    i->sample_us = 56000002;
    assert(fb_panel_update(p, i, i->sample_us) && p->target == FB_PAGE_DASH);
    step(p);
    step(p);
    assert(p->busy);
    assert(!fb_panel_update(p, i, 56000003));
    i->state = FB_FAULT;
    i->reason = FB_TIMING;
    i->permitted = false;
    assert(fb_panel_update(p, i, 56000004) && p->target == FB_PAGE_FAULT);
    assert(!p->positioned);
    drain(p);
    show(p, i, 90000000, FB_PAGE_FAULT);
    fb_frame_t timed;
    memcpy(timed, p->image, sizeof timed);
    i->off_failures = 1;
    show(p, i, 90000000, FB_PAGE_FAULT);
    assert(memcmp(timed, p->image, sizeof timed));
    i->off_failures = 0;
    i->boot = FB_TIMER_FAILED;
    show(p, i, 90000001, FB_PAGE_FAULT);
    assert(memcmp(timed, p->image, sizeof timed));
    i->state = FB_IDLE;
    i->reason = FB_OKAY;
    show(p, i, 90000002, FB_PAGE_FAULT);
    i->boot = FB_READY;
    i->disabled = true;
    show(p, i, 90000003, FB_PAGE_DASH);
    i->link = (fb_link_t){.state = FB_LINK_CONNECTED, .session = true};
    show(p, i, 90000004, FB_PAGE_LINK);
    i->link.at_us = i->link.published_us = 90000005;
    show(p, i, 90000005, FB_PAGE_DASH);
    p->image[7][127] ^= 1;
    p->page = p->col = 0;
    p->busy = true;
    s_fail = s_calls + 2;
    drain(p);
    assert(!p->active && s_calls == s_fail && !fb_panel_step(p, write_i2c));
    assert(p->sent[7][127] != p->image[7][127]);
}

/** \brief           Check clock boundaries and invalid floating values. */
static void freshness(fb_panel_input_t* i) {
    i->odom_valid = true;
    uint64_t now = i->sample_us;
    assert(fb_panel_view(i, now + 149999).odom);
    assert(!fb_panel_view(i, now + 150000).fresh);
    assert(fb_panel_view(i, now + 150000).tx_stale);
    assert(fb_panel_view(i, now + 300000).link_stale);
    assert(!fb_panel_view(i, now - 1).odom);
    i->sample_us = UINT64_MAX;
    assert(!fb_panel_view(i, 1).fresh);
    i->sample_us = now;
    i->pose.y = NAN;
    assert(!fb_panel_view(i, now).odom);
    i->sensors.sonar_status = i->sensors.imu_status = FB_SAMPLE_OK;
    assert(fb_panel_view(i, now + 50000).imu == FB_STALE);
    assert(fb_panel_view(i, now + 250000).sonar == FB_STALE);
    i->sensors.range_m = NAN;
    i->sensors.gyro[2] = INFINITY;
    assert(fb_panel_view(i, now).imu == FB_BUS_ERROR);
    assert(fb_panel_view(i, now).sonar == FB_OUT_OF_RANGE);
}

/** \brief           Verify bus accounting and the actual display shadow. */
int main(void) {
    fb_panel_t p;
    fb_panel_input_t i = {.boot = FB_READY,
                          .state = FB_IDLE,
                          .disabled = true,
                          .sensors = {.range_m = .301f}};
    first_frame(&p, &i);
    navigation(&p, &i);
    freshness(&i);
    s_calls = s_fail = s_on = 0;
    assert(fb_panel_begin(&p, write_i2c));
    assert(fb_panel_update(&p, &i, 1234));
    step(&p);
    step(&p);
    i.boot = FB_WORKER_FAILED;
    show(&p, &i, 1250, FB_PAGE_FAULT);
    assert(p.started && s_on == 1);
    i.boot = FB_READY;
    i.link = (fb_link_t){.state = FB_LINK_WAIT_AGENT, .network = true};
    for (unsigned second = 1; second <= 14; ++second) {
        i.link.at_us = second * 1000000u;
        show(&p, &i, i.link.at_us,
             second <= 10 ? FB_PAGE_DASH : FB_PAGE_WHEELS);
    }
    i.link = (fb_link_t){.state = FB_LINK_LOCAL};
    i.web = (fb_web_info_t){.available = true,
                            .ap = true,
                            .address = "192.168.4.1",
                            .pin = 12345678};
    static const fb_page_t s_pages[] = {FB_PAGE_DASH, FB_PAGE_WHEELS,
                                        FB_PAGE_SENSORS, FB_PAGE_ODOM,
                                        FB_PAGE_SYSTEM};
    for (unsigned j = 0; j < 10; ++j) {
        show(&p, &i, 15000000u + 5000000u * j,
             j % 2 ? s_pages[j / 2] : FB_PAGE_LINK);
    }
    i.state = FB_RUN;
    i.disabled = false;
    show(&p, &i, 65000000u, FB_PAGE_DASH);
    fb_view_t view = fb_panel_view(&i, 65000000u);
    clock_t start = clock();
    for (int k = 0; k < 8000; ++k)
        fb_panel_draw(p.image, &view, (fb_page_t)(k % FB_PAGE_COUNT));
    printf("PASS OLED navigation, preemption, stale, partial commit, "
           "host mean %.3f us, panel %zu B\n",
           (double)(clock() - start) * 1e6 / CLOCKS_PER_SEC / 8000, sizeof p);
    return 0;
}
