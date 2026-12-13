/**
 * \file            preview.c
 * \brief           Render synthetic scenarios through production code.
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

/** \brief           Protect both edges of the raw page buffer. */
static void save(const fb_panel_input_t* i, fb_page_t page, const char* name) {
    fb_view_t v = fb_panel_view(i, 14990000);
    struct {
        uint8_t before[16];
        fb_frame_t frame;
        uint8_t after[16];
    } guarded;
    memset(&guarded, 0xa5, sizeof guarded);
    fb_panel_draw(guarded.frame, &v, page);
    for (int j = 0; j < 16; j++)
        assert(guarded.before[j] == 0xa5 && guarded.after[j] == 0xa5);
    FILE* file = fopen(name, "wb");
    assert(file);
    assert(fwrite(guarded.frame, 1, sizeof guarded.frame, file) == 1024);
    assert(fclose(file) == 0);
}

/** \brief           Render synthetic scenarios through production code. */
int main(void) {
    fb_panel_input_t i = {.boot = FB_WORKER_READY,
                          .sample_us = 14985550,
                          .cycle = 1498,
                          .worst_us = 508,
                          .disabled = true,
                          .state = FB_IDLE,
                          .sensors = {.imu_us = 14980000,
                                      .sonar_us = 14950000,
                                      .range_m = .426f,
                                      .gyro = {0, 0, -.21f}},
                          .measured = {.32, 0, -.31, .28},
                          .valid = 15};
    save(&i, FB_PAGE_BOOT, "boot.raw");
    i.boot = FB_READY;
    save(&i, FB_PAGE_DASH, "uncal.raw");
    save(&i, FB_PAGE_WHEELS, "ports.raw");
    i.valid = 13;
    i.failed_wheel = 2;
    save(&i, FB_PAGE_WHEELS, "m2.raw");
    i.reason = FB_BAD_SAMPLE;
    i.state = FB_FAULT;
    save(&i, FB_PAGE_FAULT, "channel.raw");
    i.state = FB_IDLE;
    i.reason = FB_OKAY;
    i.valid = 15;
    i.failed_wheel = 0;
    save(&i, FB_PAGE_SENSORS, "sonar.raw");
    i.sensors.sonar_status = FB_NO_ECHO;
    save(&i, FB_PAGE_SENSORS, "echo.raw");
    i.sensors.imu_us = 14940000;
    save(&i, FB_PAGE_SENSORS, "stale.raw");
    i.sensors.sonar_status = FB_BUS_ERROR;
    i.sensors.imu_status = FB_NO_DEVICE;
    save(&i, FB_PAGE_SENSORS, "bus.raw");
    save(&i, FB_PAGE_DASH, "degraded.raw");
    i.sensors.imu_status = i.sensors.sonar_status = FB_SAMPLE_OK;
    i.sensors.imu_us = 14980000;
    save(&i, FB_PAGE_LINK, "local.raw");
    save(&i, FB_PAGE_SYSTEM, "system.raw");
    i.web = (fb_web_info_t){.available = true,
                            .ap = true,
                            .secure = true,
                            .name = "FISHBOT-3401A3C95B84",
                            .address = "192.168.4.1"};
    save(&i, FB_PAGE_LINK, "ap.raw");
    i.web.secure = false;
    save(&i, FB_PAGE_LINK, "dev.raw");
    i.web.secure = true;
    i.web.ap = false;
    strcpy(i.web.address, "192.168.128.150");
    save(&i, FB_PAGE_LINK, "sta.raw");
    i.link = (fb_link_t){.network = true, .state = FB_LINK_WAIT_AGENT};
    save(&i, FB_PAGE_LINK, "hybrid.raw");
    i.web.address[0] = 0;
    i.link = (fb_link_t){.state = FB_LINK_DISCONNECTED};
    save(&i, FB_PAGE_LINK, "lost.raw");
    i.web = (fb_web_info_t){0};
    i.link = (fb_link_t){0};
    save(&i, FB_PAGE_ODOM, "invalid.raw");
    i.odom_valid = true;
    save(&i, FB_PAGE_ODOM, "estimate.raw");
    fb_panel_input_t manual = i;
    manual.web = (fb_web_info_t){.available = true,
                                 .ap = true,
                                 .address = "192.168.4.1",
                                 .pin = 12345678};
    save(&manual, FB_PAGE_LINK, "manual_pin.raw");
    manual.state = FB_RUN;
    manual.permitted = true;
    manual.twist.x = .06;
    save(&manual, FB_PAGE_DASH, "manual_coast.raw");
    manual.twist.x = 0;
    save(&manual, FB_PAGE_DASH, "manual_neutral.raw");
    manual.write_mask = 1;
    save(&manual, FB_PAGE_DASH, "manual_conflict.raw");
    manual.write_mask = 0;
    manual.permitted = false;
    save(&manual, FB_PAGE_DASH, "manual_revoked.raw");
    i.commissioned = true;
    save(&i, FB_PAGE_DASH, "locked.raw");
    i.link = (fb_link_t){.network = true, .state = FB_LINK_WAIT_AGENT};
    save(&i, FB_PAGE_LINK, "waiting.raw");
    i.link = (fb_link_t){.state = FB_LINK_CONNECTED,
                         .network = true,
                         .synced = true,
                         .session = true,
                         .agent = true,
                         .message_us = 14961000,
                         .published_us = 14972000,
                         .at_us = 14985000};
    i.state = FB_ARMED;
    i.permitted = true;
    save(&i, FB_PAGE_DASH, "armed.raw");
    i.state = FB_RUN;
    i.disabled = false;
    i.write_mask = 15;
    i.measured[1] = .30;
    i.pose = (fb_planar_t){3.02, -1.26, -.40};
    i.twist = (fb_planar_t){.30, 0, -.15};
    save(&i, FB_PAGE_DASH, "running.raw");
    save(&i, FB_PAGE_WHEELS, "wheels.raw");
    save(&i, FB_PAGE_ODOM, "odom.raw");
    save(&i, FB_PAGE_LINK, "online.raw");
    i.twist.x = -9999.99;
    i.twist.yaw = 9999.99;
    save(&i, FB_PAGE_DASH, "extreme.raw");
    i.pose.x = INFINITY;
    i.worst_us = i.cycle = i.missed = UINT32_MAX;
    save(&i, FB_PAGE_SYSTEM, "peak.raw");
    i.link.published_us = 14000000;
    save(&i, FB_PAGE_LINK, "late.raw");
    i.link = (fb_link_t){.network = true, .state = FB_LINK_DISCONNECTED};
    i.permitted = false;
    i.disabled = true;
    i.state = FB_STOP;
    save(&i, FB_PAGE_LINK, "offline.raw");
    i.state = FB_FAULT;
    i.reason = FB_TIMING;
    save(&i, FB_PAGE_FAULT, "fault.raw");
    i.boot = FB_TIMER_FAILED;
    save(&i, FB_PAGE_FAULT, "timer.raw");
    i.boot = FB_READY;
    i.failed_wheel = 2;
    i.commissioned = false;
    i.reason = FB_OFF_FAILED;
    i.disabled = false;
    save(&i, FB_PAGE_FAULT, "off.raw");
    i.reason = FB_WRITE_FAILED;
    i.off_failures = 1;
    i.off_failed = true;
    save(&i, FB_PAGE_FAULT, "write_off.raw");
    i.disabled = true;
    i.off_failed = false;
    save(&i, FB_PAGE_FAULT, "retried.raw");
    i.timing_faults = 1;
    save(&i, FB_PAGE_FAULT, "secondary.raw");
    i.reason = FB_TIMING;
    save(&i, FB_PAGE_FAULT, "late_off.raw");
    i.off_failures = 0;
    i.reason = FB_ESTOP;
    save(&i, FB_PAGE_FAULT, "estop_late.raw");
    i = (fb_panel_input_t){.boot = FB_DRIVE_FAILED};
    save(&i, FB_PAGE_FAULT, "startup.raw");
    i = (fb_panel_input_t){
        .boot = FB_READY,
        .state = FB_IDLE,
        .sample_us = 14988000,
        .disabled = true,
        .sensors = {.imu_status = FB_NOT_READY, .sonar_status = FB_NOT_READY}};
    save(&i, FB_PAGE_SENSORS, "init.raw");
    return 0;
}
