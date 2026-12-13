/**
 * \file            startup_test.c
 * \brief           Inject startup faults and schedule the real CPU1 worker.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "app.h"
#include "control_loop.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "mailbox.h"
#include "mock_sdk.h"
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

void app_main(void);

xp_idf_i2c xp_device_imu_bus;
xp_idf_gpio xp_device_status_led;

static const char* s_case;
static jmp_buf s_yield;
static uint64_t s_now = 500000;
static unsigned s_first_reports;
static unsigned s_geometry_reports, s_encoder_reports, s_duty_reports;
static unsigned s_opens, s_closes, s_releases, s_off, s_logs;
static unsigned s_deletes, s_wakes, s_notifies, s_queue_releases;
static bool s_in_worker, s_started, s_ros, s_timer_leak_reported;
static void (*s_task)(void*);
static void* s_task_arg;
static fb_panel_read_t s_panel;
static esp_timer_create_args_t s_timer;

/** \brief           One isolated process per injection and boot. */
static bool fail(const char* name) {
    return strcmp(s_case, name) == 0;
}

void fb_test_log(const char* tag, const char* format, ...) {
    assert(!s_in_worker && tag && format);
    ++s_logs;
    if (!strcmp(tag, "geometry") || !strcmp(tag, "encoders") ||
        !strcmp(tag, "drive_caps")) {
        char line[128];
        va_list args;
        va_start(args, format);
        int size = vsnprintf(line, sizeof line, format, args);
        va_end(args);
        assert(size > 0 && (unsigned)size < sizeof line);
        if (!strcmp(tag, "geometry")) {
            assert(!strcmp(line, "nominal=mecanum_x track_mm=177 base_mm=216 "
                                 "step_nm=76159 verified=0"));
            ++s_geometry_reports;
        } else if (!strcmp(tag, "drive_caps")) {
            assert(
                !strcmp(line, "max_duty_pct=100 default_duty_pct=15 mask=1"));
            ++s_duty_reports;
        } else {
            assert(!strcmp(line, "n=2 counts=17,100,2147483648,4294967295 "
                                 "writes=0"));
            ++s_encoder_reports;
        }
    }
    if (fail("cycle-wrap") && strstr(format, "first=%lu")) {
        va_list args;
        va_start(args, format);
        assert(va_arg(args, unsigned long) == 0);
        va_end(args);
        ++s_first_reports;
    }
    if (strstr(format, "timer cleanup failed")) {
        s_timer_leak_reported = true;
    }
}

#if defined(FISHBOT_MOBILE) && !defined(FISHBOT_ROS)
bool fb_drive_open_mobile(void) {
#else
bool fb_drive_open(void) {
#endif
    assert(!s_opens);
    ++s_opens;
    return !fail("drive") && !fail("close");
}

bool fb_drive_close(void) {
    assert(!s_task);
    ++s_closes;
    return !fail("close");
}

bool fb_drive_off(void* ctx) {
    assert(!ctx && s_in_worker);
    ++s_off;
    return !fail("off");
}

bool fb_drive_write(void* ctx, unsigned wheel, double duty) {
    (void)ctx;
    (void)wheel;
    (void)duty;
    assert(false);
    return false;
}

void fb_drive_sample(fb_feedback_t* sample) {
    assert(s_in_worker);
    sample->start = s_now;
    sample->end = s_now + 20;
    s_now += 30;
    sample->count[0] = 17;
    sample->count[1] = 100;
    sample->count[2] = UINT32_C(2147483648);
    sample->count[3] = UINT32_MAX;
    sample->valid =
        fail("partial") || (fail("cycle-wrap") && s_wakes == 2) ? 13 : 15;
}

bool xp_idf_i2c_init(const xp_idf_i2c* bus) {
    assert(bus == &xp_device_imu_bus);
    return !fail("i2c");
}

bool xp_idf_gpio_init(const xp_idf_gpio* led) {
    assert(led == &xp_device_status_led);
    return !fail("gpio");
}

esp_err_t xp_idf_io_release_all(void) {
    assert(!s_started);
    ++s_releases;
    return fail("cleanup") ? -1 : ESP_OK;
}

bool fb_sensors_prepare(void) {
    return !fail("prepare");
}

bool fb_sensors_start(const xp_idf_i2c* bus, const xp_idf_gpio* led,
                      fb_panel_read_t panel) {
    assert(!fail("prepare") && panel);
    assert((bus == NULL) == fail("i2c"));
    assert((led == NULL) == fail("gpio"));
    fb_panel_input_t view = {0};
    panel(&view);
    assert(view.boot == (s_closes ? FB_DRIVE_FAILED : FB_DRIVE_READY));
    if (fail("sensors") || fail("cleanup")) {
        return false;
    }
    s_panel = panel;
    s_started = true;
    return true;
}

void fb_sensors_release_queues(void) {
    assert(!s_started);
    ++s_queue_releases;
}

void fb_sensors_get(fb_readings_t* out) {
#ifndef FISHBOT_MOBILE
    assert(!s_in_worker);
#endif
    *out =
        (fb_readings_t){.imu_status = s_started ? FB_SAMPLE_OK : FB_NO_DEVICE};
    out->supply_mv = fail("usb") ? 4870 : 11700;
    out->supply_ready = !fail("usb");
}

#ifdef FISHBOT_MOBILE
static bool s_mobile_started;

void fb_mobile_start(void) {
    assert(!s_notifies && s_task && !s_mobile_started);
    s_mobile_started = true;
}

bool fb_mobile_manual(void) {
    assert(s_mobile_started);
    return !fail("observe");
}

void fb_mobile_panel(fb_panel_input_t* out) {
    out->web.available = s_mobile_started;
}
#endif

#ifdef FISHBOT_ROS
void fb_ros_start(void) {
    assert(!s_notifies && s_task && !s_ros);
    s_ros = true;
}
#endif

int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, TaskHandle_t* handle,
                            int cpu) {
    assert(!s_closes && !s_task && task && cpu == 1 && priority == 18);
    assert(!strcmp(name, "control") && stack == 8192);
    if (fail("worker")) {
        return -1;
    }
    s_task = task;
    s_task_arg = arg;
    *handle = &s_task;
    return pdPASS;
}

void xTaskNotifyGive(TaskHandle_t task) {
#ifdef FISHBOT_ROS
    assert(s_ros);
#else
    assert(!s_ros);
#endif
    assert(s_task && task == &s_task);
    ++s_notifies;
}

unsigned ulTaskNotifyTake(int clear, int wait) {
    assert(clear == pdTRUE && s_in_worker);
    if (!s_wakes++) {
        assert(wait == portMAX_DELAY && s_notifies == 1);
        return 1;
    }
    assert(wait == 15 && s_timer.callback);
    if (s_wakes == 4) {
        longjmp(s_yield, 1);
    }
    s_now = 500000 + (s_wakes - 1) * 10000;
    if (s_wakes == 3) {
        fb_control_snapshot_t first;
        fb_readings_t sensors;
        s_in_worker = false;
        assert(fb_snapshot(&first, &sensors));
        assert(first.cycle == (fail("cycle-wrap") ? 0u : 1u) && !first.valid &&
               !first.odom_valid);
        s_in_worker = true;
        if (fail("timeout")) {
            s_now += 5000;
            return 0;
        }
    }
    s_timer.callback(s_timer.arg);
    if (s_wakes == 3 && fail("skipped")) {
        s_timer.callback(s_timer.arg);
        return 2;
    }
    return 1;
}

void vTaskSuspend(TaskHandle_t task) {
    assert(!task && s_in_worker);
    longjmp(s_yield, 1);
}

void vTaskDelay(unsigned ms) {
    assert(ms == 1000 && !s_in_worker);
    longjmp(s_yield, 1);
}

int64_t esp_timer_get_time(void) {
    static int s_reads;
    if (s_in_worker && s_now >= 520030) {
        ++s_reads;
        if (fail("publish-late") && s_reads == 2)
            s_now = 530000;
        if (fail("late-rewind"))
            s_now = s_reads == 2 ? 530010 : s_reads > 2 ? 529900 : s_now;
        if (fail("copy-late") && s_reads == 4)
            s_now = 530001;
        if (fail("copy-rewind") && s_reads == 4)
            s_now = 520029;
    }
    return (int64_t)s_now;
}

esp_err_t esp_timer_create(const esp_timer_create_args_t* args,
                           esp_timer_handle_t* timer) {
    assert(args->dispatch_method == ESP_TIMER_TASK);
    if (fail("cycle-wrap"))
        ((fb_controller_t*)s_task_arg)->cycle = UINT32_MAX;
    if (fail("timer-create")) {
        return -1;
    }
    s_timer = *args;
    *timer = &s_timer;
    return ESP_OK;
}

esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period) {
    assert(timer == &s_timer && period == 10000);
    return fail("timer-start") || fail("timer-delete") ? -1 : ESP_OK;
}

esp_err_t esp_timer_delete(esp_timer_handle_t timer) {
    assert(timer == &s_timer);
    ++s_deletes;
    return fail("timer-delete") ? -1 : ESP_OK;
}

unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task) {
    assert(task == &s_task && !s_in_worker);
    return 1;
}

unsigned heap_caps_get_minimum_free_size(int caps) {
    assert(caps == MALLOC_CAP_INTERNAL && !s_in_worker);
    return 1;
}

unsigned heap_caps_get_largest_free_block(int caps) {
    return heap_caps_get_minimum_free_size(caps);
}

/** \brief           Race stop against a command already copied by CPU1. */
static void check_mailbox(void) {
    fb_request_t r = {.session = 1, .token = 3, .seq = 4};
    fb_mailbox_t m;
    fb_link_session(1);
    fb_mailbox_take(&m);
    assert(m.revoke && m.session == 1);
    fb_link_enable(&r);
    fb_link_drive(&r);
    ++r.seq;
    fb_link_drive(&r);
    r.seq = 0;
    fb_mailbox_take(&m);
    assert(m.has_enable && m.has_drive && m.enable.seq == 4 &&
           m.drive.seq == 5);
    assert(!fb_mailbox_cancelled(NULL));
    fb_link_stop();
    assert(fb_mailbox_cancelled(NULL));
    fb_mailbox_take(&m);
    assert(m.revoke && !m.has_drive && !m.has_enable);
    for (int i = 0; i < 3; ++i) {
        fb_request_t changed = r;
        changed.seq = i == 0 ? r.seq : r.seq + 1;
        changed.session += i == 1;
        changed.token += i == 2;
        fb_link_drive(&r);
        fb_link_drive(&changed);
        assert(fb_mailbox_cancelled(NULL));
        fb_mailbox_take(&m);
        assert(m.revoke);
    }
    fb_link_drive(&r);
    fb_link_session(0);
    fb_mailbox_take(&m);
    assert(!m.session && m.revoke && !m.has_drive);
    fb_link_session(0);
    fb_mailbox_take(&m);
    assert(!m.session && !m.revoke);
    fb_link_stop();
    fb_link_session(0);
    fb_mailbox_take(&m);
    assert(m.revoke);
    fb_link_t link;
    fb_mailbox_read_link(&link);
#ifdef FISHBOT_ROS
    assert(link.state == FB_LINK_WAIT_NET);
#else
    assert(link.state == FB_LINK_LOCAL);
#endif
    link.at_us = 42;
    fb_link_status(&link);
    link.at_us = 0;
    fb_mailbox_read_link(&link);
    assert(link.at_us == 42);
}

/** \brief           Stop simulation only at a real wait point. */
static void check_worker(void) {
    fb_panel_input_t panel = {.sensors = {.imu_seq = 91}};
    fb_control_snapshot_t copy;
    fb_readings_t values;
    fb_control_read_panel(&panel);
    assert(panel.boot == FB_WORKER_READY && !panel.permitted);
    assert(!fb_snapshot(&copy, &values));
    s_in_worker = true;
    if (setjmp(s_yield) == 0) {
        s_task(s_task_arg);
        assert(false);
    }
    s_in_worker = false;
    fb_control_report();
    assert(fb_snapshot(&copy, &values));
    assert(s_encoder_reports == (unsigned)(copy.valid == 15));
    assert(values.imu_status == (s_started ? FB_SAMPLE_OK : FB_NO_DEVICE));
    assert(copy.sample_us == s_now && !copy.commissioned && !copy.write_mask);
#ifdef FISHBOT_MOBILE
    assert(copy.local_manual == fb_mobile_manual());
    assert(copy.channel_mask == (copy.local_manual ? 15u : 1u));
    if (copy.local_manual && copy.valid == 15)
        assert(copy.supply_ready == !fail("usb"));
    assert(!copy.session && !copy.idle_token && !copy.arm_epoch);
#else
    assert(!copy.local_manual && copy.channel_mask == 1);
#endif
    assert(copy.disabled != fail("off"));
    fb_control_read_panel(&panel);
    assert(panel.sensors.imu_seq == 91 && panel.link.at_us == 42);
    assert(!panel.permitted && !panel.commissioned);
    bool timer =
        fail("timer-create") || fail("timer-start") || fail("timer-delete");
    bool timing = timer || fail("timeout") || fail("skipped");
    assert(panel.boot == (timer ? FB_TIMER_FAILED : FB_READY));
    bool publication = fail("publish-late") || fail("late-rewind") ||
                       fail("copy-late") || fail("copy-rewind");
    assert(s_off == (timer ? 1U : publication ? 3U : 2U));
    assert(panel.off_failures == copy.off_failures &&
           panel.disabled == copy.disabled);
    assert(copy.off_failures == (fail("off") ? 2u : 0));
    assert(panel.timing_faults == copy.timing_faults);
    if (publication) {
        assert(copy.timing_faults == 1 && copy.timing_failed);
        assert(!copy.odom_valid && !copy.valid && !copy.arm_epoch);
    }
    assert(s_deletes == (unsigned)(timer && !fail("timer-create")));
    assert(s_timer_leak_reported == fail("timer-delete"));
    assert(copy.missed == (unsigned)timing);
    if (fail("publish-late")) {
        assert(copy.reason == FB_TIMING && copy.state == FB_FAULT);
        assert(!copy.valid && copy.disabled && copy.worst_us == 10000);
    } else if (publication) {
        assert(copy.state == FB_FAULT && copy.reason == FB_TIMING &&
               copy.disabled);
        assert(copy.worst_us == (fail("late-rewind") ? 10010u
                                 : fail("copy-late") ? 10001u
                                                     : 30u));
    } else if (fail("cycle-wrap")) {
        assert(copy.state == FB_FAULT && copy.reason == FB_BAD_SAMPLE);
        assert(copy.cycle == 1 && s_first_reports == 1);
        fb_control_report();
        assert(s_first_reports == 2);
    } else if (timing || fail("partial") || fail("off")) {
        assert(copy.state == FB_FAULT && !copy.valid);
        assert(copy.reason == (timing            ? FB_TIMING
                               : fail("partial") ? FB_BAD_SAMPLE
                                                 : FB_OFF_FAILED));
    } else {
        assert(copy.state == FB_IDLE && copy.valid == 15);
        assert(copy.counts[1] == 100 && copy.cycle == 2);
        copy.counts[1] = 0;
        assert(fb_snapshot(&copy, &values) && copy.counts[1] == 100);
    }
    s_now += 149999;
    assert(fb_snapshot(&copy, &values));
    ++s_now;
    assert(!fb_snapshot(&copy, &values));
    unsigned prior = s_encoder_reports;
    fb_control_report();
    assert(s_encoder_reports == prior);
    fb_control_read_panel(&panel);
    assert(panel.state == copy.state && !panel.valid && !panel.odom_valid);
    assert(!panel.permitted);
}

/** \brief           Verify ownership, repeated entry, and effective state. */
int main(int argc, char** argv) {
    assert(argc == 2);
    s_case = argv[1];
    check_mailbox();
    if (setjmp(s_yield) == 0) {
        app_main();
    }
    app_main();
    assert(s_opens == 1);
    if (fail("drive") || fail("close") || fail("worker")) {
        assert(!s_task && !s_ros && !s_notifies && s_closes == 1);
        fb_panel_input_t panel = {0};
        assert(s_panel && !s_queue_releases && !s_releases);
        s_panel(&panel);
        assert(panel.boot ==
               (fail("worker") ? FB_WORKER_FAILED : FB_DRIVE_FAILED));
        assert(!panel.permitted && !panel.valid);
    } else {
        assert(!s_closes && s_task && s_notifies == 1);
        bool degraded = fail("sensors") || fail("prepare") || fail("cleanup");
        assert(s_queue_releases == (unsigned)degraded);
        assert(s_releases == (unsigned)degraded && s_started != degraded);
        check_worker();
    }
    assert(s_geometry_reports == (unsigned)(!fail("drive") && !fail("close")));
    assert(s_geometry_reports == s_duty_reports);
    assert(s_logs > 0);
    return 0;
}
