/**
 * \file            control_loop.c
 * \brief           Run periodic control and publish bounded value copies.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "control_loop.h"
#include "app.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fishbot/board.h"
#include "fishbot/drive.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mailbox.h"
#include "profile.h"
#include <string.h>

typedef struct {
    uint32_t cycle, wake_count;
    uint64_t release, start, end, prior, done;
} fb_fault_trace_t;

enum { FB_SNAPSHOT_AGE_US = 150000 };

static TaskHandle_t s_worker;
/* The lock protects only fixed-size copies, never log or bus calls. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static fb_boot_t s_boot = FB_STARTING;
static fb_control_snapshot_t s_latest;
static fb_fault_trace_t s_first_fault;
static uint32_t s_latency[101];
static uint32_t s_worst_wake, s_worst_sample, s_worst_work, s_worst_copy;
static esp_err_t s_timer_cleanup;

/** \brief           Use the same monotonic clock as hardware sampling. */
static uint64_t clock_us(void* ctx) {
    (void)ctx;
    return (uint64_t)esp_timer_get_time();
}

/** \brief           The timer task only signals the worker. */
static void release_control(void* arg) {
    xTaskNotifyGive((TaskHandle_t)arg);
}

/** \brief           Direction was applied once by the controller. */
static bool write_wheel(void* ctx, unsigned wheel, double duty) {
    return fb_drive_write(ctx, fb_map_socket(&s_board_mapping, wheel), duty);
}

void fb_control_boot(fb_boot_t boot) {
    portENTER_CRITICAL(&s_lock);
    s_boot = boot;
    portEXIT_CRITICAL(&s_lock);
}

/** \brief           CPU1 is the sole writer after the initial release. */
static void publish(fb_controller_t* c, const fb_feedback_t* sample,
                    const fb_actuator_t* actuator, uint32_t wakes,
                    uint64_t prior, fb_boot_t boot) {
    static uint32_t s_copy;
    uint64_t begin = clock_us(NULL);
    fb_control_snapshot_t next = {
        .previous = c->previous,
        .deadline = c->deadline,
        .session = c->session,
        .idle_token = c->idle_token,
        .arm_epoch = c->arm_epoch,
        .request_id = c->request_id,
        .last_seq = c->last_seq,
        .cycle = c->cycle,
        .worst_us = c->worst_us,
        .faults = c->faults,
        .channel_mask = c->cfg.channel_mask,
        .failed_wheel = c->failed_wheel,
        .write_mask = c->write_mask,
        .valid = c->odom_valid ? sample->valid : 0,
        .commissioned = c->cfg.commissioned,
        .disabled = c->disabled,
        .odom_valid = c->odom_valid,
        .state = c->state,
        .reason = c->reason,
        .pose = c->pose,
        .twist = c->twist,
    };
    next.imu_fused = c->odom_valid && c->estimate.imu_fused;
    for (int i = 0; i < 9; ++i) {
        next.pose_cov[i] = (float)c->estimate.pose_cov[i];
        next.twist_cov[i] = (float)c->estimate.twist_cov[i];
    }
    memcpy(next.counts, c->counts, sizeof next.counts);
    memcpy(next.measured, c->measured, sizeof next.measured);

    portENTER_CRITICAL(&s_lock);
    uint64_t done = clock_us(NULL);
    if (!fb_control_checkpoint(c, sample, done)) {
        portEXIT_CRITICAL(&s_lock);
        fb_control_off(c, actuator);
        next.state = c->state;
        next.reason = c->reason;
        next.disabled = c->disabled;
        next.faults = c->faults;
        next.deadline = next.idle_token = next.arm_epoch = 0;
        next.valid = 0;
        next.odom_valid = next.imu_fused = false;
        portENTER_CRITICAL(&s_lock);
    }
    next.sample_us = done;
    next.worst_us = c->worst_us;
    uint64_t elapsed = done - sample->release;
    next.missed = s_latest.missed + (wakes ? wakes - 1U : 1U);
    uint64_t latency = sample->start - sample->release;
    uint64_t span = sample->end - sample->start;
    uint64_t work = begin - sample->end;
    if (latency > s_worst_wake && latency <= UINT32_MAX)
        s_worst_wake = (uint32_t)latency;
    if (span > s_worst_sample && span <= UINT32_MAX)
        s_worst_sample = (uint32_t)span;
    if (work > s_worst_work && work <= UINT32_MAX)
        s_worst_work = (uint32_t)work;
    s_worst_copy = s_copy;
    s_latest = next;
    s_boot = boot;
    ++s_latency[elapsed >= FB_PERIOD_US ? 100 : elapsed / 100];
    if (!s_first_fault.cycle && c->state == FB_FAULT) {
        s_first_fault = (fb_fault_trace_t){
            c->cycle, wakes, sample->release, sample->start, sample->end,
            prior,    done};
    }
    portEXIT_CRITICAL(&s_lock);
    /* Include construction and lock wait. Publish the previous copy cost on
     * the next release, without another cross-core critical section. */
    uint64_t copy = clock_us(NULL) - begin;
    if (copy > s_copy && copy <= UINT32_MAX)
        s_copy = (uint32_t)copy;
}

/** \brief           Single writer of PI state, baselines and motor commands. */
static void control_loop(void* arg) {
    fb_controller_t* c = arg;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const fb_actuator_t actuator = {NULL, clock_us, fb_mailbox_cancelled,
                                    write_wheel, fb_drive_off};
    esp_timer_handle_t timer = NULL;
    const esp_timer_create_args_t args = {
        .callback = release_control,
        .arg = s_worker,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "drive_tick",
    };
    esp_err_t created = esp_timer_create(&args, &timer);
    uint64_t release = clock_us(NULL) + FB_PERIOD_US;
    if (created != ESP_OK ||
        esp_timer_start_periodic(timer, FB_PERIOD_US) != ESP_OK) {
        if (created == ESP_OK) {
            esp_err_t status = esp_timer_delete(timer);
            portENTER_CRITICAL(&s_lock);
            s_timer_cleanup = status;
            portEXIT_CRITICAL(&s_lock);
        }
        /* The first scheduled release is still in the future. Record the
         * failed start in the current time domain, not at that deadline. */
        uint64_t now = clock_us(NULL);
        fb_feedback_t bad = {
            .release = now, .start = now, .end = now, .missed = true};
        fb_control_step(c, &bad, &(fb_mailbox_t){0}, &actuator);
        publish(c, &bad, &actuator, 0, 0, FB_TIMER_FAILED);
        /* Keep task-owned storage valid even if the timer failed to drain. */
        for (;;) {
            vTaskSuspend(NULL);
        }
    }

    for (;;) {
        uint32_t wakes = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(15));
        fb_feedback_t sample = {.release = release, .missed = wakes != 1};
        fb_mailbox_t commands;
        fb_mailbox_take(&commands);
        uint64_t prior = c->previous;
        int axis = c->cfg.imu_axis;
        if (axis) {
            fb_readings_t r;
            fb_sensors_get(&r);
            if (r.imu_status == FB_SAMPLE_OK) {
                sample.imu_us = r.imu_us;
                sample.imu_seq = r.imu_seq;
                sample.yaw_radps =
                    axis > 0 ? r.gyro[axis - 1] : -r.gyro[-axis - 1];
            }
        }
        fb_drive_sample(&sample);
        fb_map_feedback(&s_board_mapping, &sample);
        fb_control_step(c, &sample, &commands, &actuator);
        publish(c, &sample, &actuator, wakes, prior, FB_READY);
        /* Coalesced notifications fault. Never replay stale control steps. */
        release += (uint64_t)wakes * FB_PERIOD_US;
    }
}

bool fb_control_create(void) {
    /* The parked worker acquires exclusive ownership on successful creation. */
    static fb_controller_t s_owner;
    fb_calibration_t logical;
    if (s_worker ||
        !fb_map_calibration(&s_board_mapping, &s_board_profile, &logical)) {
        return false;
    }
    fb_control_init(&s_owner, &logical);
    return s_owner.state != FB_FAULT &&
           xTaskCreatePinnedToCore(control_loop, "control", 8192, &s_owner, 18,
                                   &s_worker, 1) == pdPASS;
}

void fb_control_release(void) {
    xTaskNotifyGive(s_worker);
}

/** \brief           Copy even stale state so diagnostics retain first fault. */
static bool read_cycle(fb_control_snapshot_t* control, fb_boot_t* boot) {
    portENTER_CRITICAL(&s_lock);
    *control = s_latest;
    *boot = s_boot;
    portEXIT_CRITICAL(&s_lock);
    uint64_t now = clock_us(NULL);
    return (*boot == FB_READY || *boot == FB_TIMER_FAILED) &&
           now >= control->sample_us &&
           now - control->sample_us < FB_SNAPSHOT_AGE_US;
}

bool fb_snapshot(fb_control_snapshot_t* control, fb_readings_t* sensors) {
    fb_boot_t boot;
    if (!read_cycle(control, &boot)) {
        return false;
    }
    fb_sensors_get(sensors);
    return true;
}

void fb_control_read_panel(fb_panel_input_t* out) {
    fb_control_snapshot_t c;
    bool fresh = read_cycle(&c, &out->boot);
    fb_mailbox_read_link(&out->link);
    out->state = c.state;
    out->reason = c.reason;
    out->sample_us = c.sample_us;
    out->cycle = c.cycle;
    out->worst_us = c.worst_us;
    out->missed = c.missed;
    out->commissioned = c.commissioned;
    out->disabled = c.disabled;
    out->odom_valid = fresh && c.odom_valid;
    out->permitted = fresh && c.commissioned && c.arm_epoch &&
                     (c.state == FB_ARMED || c.state == FB_RUN) &&
                     clock_us(NULL) < c.deadline && !fb_mailbox_cancelled(NULL);
    out->valid = fresh ? c.valid : 0;
    out->failed_wheel = c.failed_wheel;
    out->write_mask = c.write_mask;
    out->pose = c.pose;
    out->twist = c.twist;
    memcpy(out->measured, c.measured, sizeof out->measured);
}

/** \brief           Copy the histogram before processing it at low priority. */
static void report_timing(void) {
    uint64_t total = 0, cumulative = 0;
    uint32_t p50 = 0, p95 = 0, p99 = 0;
    uint32_t histogram[101];
    portENTER_CRITICAL(&s_lock);
    unsigned wake = s_worst_wake, span = s_worst_sample;
    unsigned work = s_worst_work, copy = s_worst_copy;
    fb_fault_trace_t f = s_first_fault;
    esp_err_t cleanup = s_timer_cleanup;
    memcpy(histogram, s_latency, sizeof histogram);
    portEXIT_CRITICAL(&s_lock);
    for (int i = 0; i <= 100; ++i) {
        total += histogram[i];
    }
    if (!total) {
        return;
    }
    for (int i = 0; i <= 100; ++i) {
        cumulative += histogram[i];
        if (!p50 && 2 * cumulative >= total)
            p50 = (i + 1) * 100;
        if (!p95 && 20 * cumulative >= 19 * total)
            p95 = (i + 1) * 100;
        if (cumulative >= total - total / 100) {
            p99 = (i + 1) * 100;
            break;
        }
    }
    ESP_LOGI("timing", "cycles=%lu p99_bucket_us=%lu overrun=%lu",
             (unsigned long)total, (unsigned long)p99,
             (unsigned long)histogram[100]);
    ESP_LOGI("timing",
             "p50_us=%u p95_us=%u wake_us=%u sample_us=%u "
             "work_us=%u copy_us=%u",
             (unsigned)p50, (unsigned)p95, wake, span, work, copy);
    if (cleanup != ESP_OK) {
        ESP_LOGE("timing", "timer cleanup failed=%d", cleanup);
    }
    if (f.cycle) {
        ESP_LOGE("timing",
                 "first=%lu wake=%lu release=%llu start=%llu end=%llu "
                 "prior=%llu done=%llu",
                 (unsigned long)f.cycle, (unsigned long)f.wake_count, f.release,
                 f.start, f.end, f.prior, f.done);
    }
}

void fb_control_report(void) {
    fb_control_snapshot_t c;
    fb_readings_t r;
    if (fb_snapshot(&c, &r)) {
        ESP_LOGI(
            "fishbot",
            "n=%lu state=%u reason=%u disabled=%d commissioned=%d "
            "max_us=%lu imu=%u range=%u stack=%u heap_min=%u largest=%u",
            (unsigned long)c.cycle, c.state, c.reason, c.disabled,
            c.commissioned, (unsigned long)c.worst_us, r.imu_status,
            r.sonar_status, (unsigned)uxTaskGetStackHighWaterMark(s_worker),
            (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    }
    report_timing();
}
