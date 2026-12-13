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
static fb_control_snapshot_t s_snapshots[2];
static unsigned s_visible;
static fb_fault_trace_t s_first_fault;
static bool s_has_first_fault;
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

/** \brief           Saturate outliers, never subtract an inverted span. */
static void record_max(uint32_t* peak, uint64_t start, uint64_t end) {
    if (end >= start && end - start > *peak)
        *peak = end - start > UINT32_MAX ? UINT32_MAX : (uint32_t)(end - start);
}

/** \brief           Finalize the same worker facts for every consumer. */
static void status(fb_control_snapshot_t* out, const fb_controller_t* c,
                   uint64_t now) {
    out->sample_us = now;
    out->deadline = c->deadline;
    out->idle_token = c->idle_token;
    out->arm_epoch = c->arm_epoch;
    out->state = c->state;
    out->reason = c->reason;
    out->faults = c->faults;
    out->worst_us = c->worst_us;
    out->fault_write_mask = c->fault_write_mask;
    out->off_failed = c->off_failed;
    out->off_failures = c->off_failures;
    out->timing_failed = c->timing_failed;
    out->timing_faults = c->timing_faults;
    out->disabled = c->disabled;
    out->duty_limit = c->duty_limit;
    out->pid = c->pid;
    out->stationary = c->disabled && c->quiet_since && now >= c->quiet_since &&
                      now - c->quiet_since >= 100000;
    memcpy(out->duty, c->duty, sizeof out->duty);
    memcpy(out->target, c->target, sizeof out->target);
    out->odom_valid = c->odom_valid;
    out->imu_fused = c->odom_valid && c->estimate.imu_fused;
    if (!c->odom_valid)
        out->valid = 0;
}

/** \brief           CPU1 is the sole writer after the initial release. */
static void publish(fb_controller_t* c, const fb_feedback_t* sample,
                    const fb_actuator_t* actuator, uint32_t wakes,
                    uint64_t prior, fb_boot_t boot) {
    uint64_t begin = clock_us(NULL);
    bool handled = c->timing_failed;
    bool valid = fb_control_checkpoint(c, sample, begin);
    fb_control_snapshot_t next = {
        .previous = c->previous,
        .session = c->session,
        .request_id = c->request_id,
        .last_seq = c->last_seq,
        .cycle = c->cycle,
        .channel_mask = c->cfg.channel_mask,
        .failed_wheel = c->failed_wheel,
        .write_mask = c->write_mask,
        .valid = c->odom_valid ? sample->valid : 0,
        .commissioned = c->cfg.commissioned,
        .local_manual = c->cfg.local_manual,
        .supply_ready = sample->supply_ready,
        .supply_mv = sample->supply_mv,
        .stall = c->stall,
        .pose = c->pose,
        .twist = c->twist,
    };
    for (int i = 0; i < 9; ++i) {
        next.pose_cov[i] = (float)c->estimate.pose_cov[i];
        next.twist_cov[i] = (float)c->estimate.twist_cov[i];
    }
    memcpy(next.counts, c->counts, sizeof next.counts);
    if (c->cfg.local_manual && c->state == FB_RUN) {
        for (unsigned i = 0; i < 4; ++i) {
            if (c->stall_us[i] >= FB_PROGRESS_WARN_US && c->duty[i])
                next.no_progress |= 1u << i;
            if (c->high_us[i] > next.high_us)
                next.high_us = c->high_us[i];
        }
    }
    memcpy(next.measured, c->measured, sizeof next.measured);

    /* Stage in the invisible slot. A reader never races an unvalidated
     * copy, including when the copy or first unlock crosses the deadline. */
    portENTER_CRITICAL(&s_lock);
    valid &= fb_control_checkpoint(c, sample, clock_us(NULL));
    unsigned slot = s_visible ^ 1u;
    uint32_t missed = s_snapshots[s_visible].missed;
    uint32_t delta = wakes ? wakes - 1U : 1U;
    next.missed = delta > UINT32_MAX - missed ? UINT32_MAX : missed + delta;
    s_snapshots[slot] = next;
    portEXIT_CRITICAL(&s_lock);

    portENTER_CRITICAL(&s_lock);
    uint64_t done = clock_us(NULL);
    valid &= fb_control_checkpoint(c, sample, done);
    status(&s_snapshots[slot], c, done);
    s_visible = slot;
    s_boot = boot;
    if (!valid && !handled) {
        /* An invalid transaction is already visible with no permission.
         * Never call the port while holding the cross-core lock. */
        portEXIT_CRITICAL(&s_lock);
        fb_control_off(c, actuator);
        fb_control_checkpoint(c, sample, clock_us(NULL));
        portENTER_CRITICAL(&s_lock);
        done = clock_us(NULL);
        fb_control_checkpoint(c, sample, done);
        status(&s_snapshots[slot], c, done);
    }
    record_max(&s_worst_wake, sample->release, sample->start);
    record_max(&s_worst_sample, sample->start, sample->end);
    record_max(&s_worst_work, sample->end, begin);
    record_max(&s_worst_copy, begin, done);
    /* An invalid span is not a latency measurement. Only an observed
     * deadline crossing goes into the overflow bucket. */
    if (!c->timing_failed || c->overrun) {
        unsigned bucket =
            c->overrun ? 100u : (unsigned)((done - sample->release) / 100);
        if (s_latency[bucket] != UINT32_MAX)
            ++s_latency[bucket];
    }
    if (!s_has_first_fault && c->state == FB_FAULT) {
        s_has_first_fault = true;
        s_first_fault = (fb_fault_trace_t){
            c->cycle,    wakes, sample->release, sample->start,
            sample->end, prior, c->checked_us};
    }
    portEXIT_CRITICAL(&s_lock);
}

/** \brief           Single writer of regulator state, baselines and motor
 * commands. */
static void control_loop(void* arg) {
    fb_controller_t* c = arg;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#if defined(FISHBOT_MOBILE) && !defined(FISHBOT_ROS)
    /* Network startup has completed. Bind the manual capability once, before
     * sampling, only for this car's identity wheel map and polarities. */
    if (fb_mobile_manual() && !c->cfg.commissioned &&
        c->cfg.g.type == FB_MECANUM_X && c->cfg.channel_mask == 1) {
        fb_calibration_t local = c->cfg;
        local.local_manual = true;
        for (unsigned i = 0; i < 4; ++i) {
            int sign = (i & 1u) ? -1 : 1;
            if (fb_map_socket(&s_board_mapping, i) != i ||
                local.encoder_sign[i] != sign || local.motor_sign[i] != -sign)
                local.local_manual = false;
        }
        if (local.local_manual) {
            local.channel_mask = 15;
            local.manual_min_mv = FB_SUPPLY_MIN_MV;
            local.ff_knee_mps = local.g.max_mps;
            local.g.max_mps = local.limits.linear_mps = FB_MANUAL_MPS;
            local.limits.yaw_radps = FB_MANUAL_YAW;
            local.manual_pid = (fb_pid_t)FB_MANUAL_PID;
            local.limits.accel_mps2 = local.limits.decel_mps2 = FB_MANUAL_ACCEL;
            local.limits.jerk_mps3 = FB_MANUAL_JERK;
            local.ff_offset = FB_MANUAL_OFFSET;
            local.ff_blend_mps = FB_MANUAL_BLEND_MPS;
            local.ff_quadratic = FB_MANUAL_QUADRATIC;
            fb_control_init(c, &local);
        }
    }
#endif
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
    uint64_t initial = clock_us(NULL);
    uint64_t release = UINT64_MAX - initial < FB_PERIOD_US
                           ? UINT64_MAX
                           : initial + FB_PERIOD_US;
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
        if (axis || c->cfg.local_manual) {
            fb_readings_t r;
            fb_sensors_get(&r);
            sample.supply_mv = r.supply_mv;
            sample.supply_ready =
                r.supply_ready && r.supply_mv >= FB_SUPPLY_MIN_MV;
            if (c->cfg.local_manual && !sample.supply_ready &&
                commands.mobile) {
                /* Discard the entire lease before consuming the copied frame.
                 * Restoring supply cannot replay a joystick command. */
                commands = (fb_mailbox_t){.revoke = true};
                fb_mobile_submit(&commands);
            }
            if (axis && r.imu_status == FB_SAMPLE_OK) {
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
        uint64_t advance = (uint64_t)wakes * FB_PERIOD_US;
        release =
            UINT64_MAX - release < advance ? UINT64_MAX : release + advance;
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
    ESP_LOGI("geometry",
             "nominal=%s track_mm=%u base_mm=%u step_nm=%u verified=%u",
             logical.g.type == FB_MECANUM_X ? "mecanum_x" : "differential",
             (unsigned)(logical.g.track_m * 1000 + .5),
             (unsigned)(logical.g.wheelbase_m * 1000 + .5),
             (unsigned)(logical.g.meters_per_count[0] * 1e9 + .5),
             (unsigned)s_board_mapping.verified);
    ESP_LOGI("drive_caps", "max_duty_pct=%u default_duty_pct=%u mask=%u",
             (unsigned)(logical.max_duty * 100),
             (unsigned)(logical.default_duty * 100), logical.channel_mask);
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
    *control = s_snapshots[s_visible];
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
    out->permitted = fresh && (c.commissioned || c.local_manual) &&
                     c.arm_epoch &&
                     (c.state == FB_ARMED || c.state == FB_RUN) &&
                     clock_us(NULL) < c.deadline && !fb_mailbox_cancelled(NULL);
    out->valid = fresh ? c.valid : 0;
    out->failed_wheel = c.failed_wheel;
    out->write_mask = c.write_mask;
    out->fault_write_mask = c.fault_write_mask;
    out->off_failed = c.off_failed;
    out->off_failures = c.off_failures;
    out->timing_failed = c.timing_failed;
    out->timing_faults = c.timing_faults;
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
    bool has_first_fault = s_has_first_fault;
    const fb_control_snapshot_t* current = &s_snapshots[s_visible];
    uint32_t off_failures = current->off_failures;
    uint32_t timing_faults = current->timing_faults;
    unsigned mask = current->fault_write_mask;
    unsigned off_failed = current->off_failed;
    unsigned disabled = current->disabled;
    unsigned reason = current->reason;
    esp_err_t cleanup = s_timer_cleanup;
    memcpy(histogram, s_latency, sizeof histogram);
    portEXIT_CRITICAL(&s_lock);
    for (int i = 0; i <= 100; ++i) {
        total += histogram[i];
    }
    for (int i = 0; total && i <= 100; ++i) {
        cumulative += histogram[i];
        uint32_t upper = i == 100 ? UINT32_MAX : (uint32_t)(i + 1) * 100;
        if (!p50 && 2 * cumulative >= total)
            p50 = upper;
        if (!p95 && 20 * cumulative >= 19 * total)
            p95 = upper;
        if (cumulative >= total - total / 100) {
            p99 = upper;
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
    if (has_first_fault) {
        ESP_LOGE("timing",
                 "reason=%u first_mask=%u off_failed=%u "
                 "off_failures=%lu timing_faults=%lu sw_off=%u",
                 reason, mask, off_failed, (unsigned long)off_failures,
                 (unsigned long)timing_faults, disabled);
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
            "max_us=%lu imu=%u range=%u stack=%u heap_min=%u largest=%u "
            "local_manual=%u active_mask=%u input_mv=%u supply_ready=%u",
            (unsigned long)c.cycle, c.state, c.reason, c.disabled,
            c.commissioned, (unsigned long)c.worst_us, r.imu_status,
            r.sonar_status, (unsigned)uxTaskGetStackHighWaterMark(s_worker),
            (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
            (unsigned)c.local_manual, c.channel_mask, (unsigned)c.supply_mv,
            (unsigned)c.supply_ready);
        if (c.reason == FB_STALLED)
            ESP_LOGE("fishbot",
                     "F008 M%u driven_us=%u pwm_permille=%d target_mmps=%d "
                     "input_mv=%u",
                     c.failed_wheel, (unsigned)c.stall.driven_us,
                     (int)(1000 * c.stall.duty),
                     (int)(1000 * c.stall.target_mps),
                     (unsigned)c.stall.supply_mv);
        if (!c.commissioned && c.valid == 15) {
            ESP_LOGI("encoders", "n=%lu counts=%lu,%lu,%lu,%lu writes=%u",
                     (unsigned long)c.cycle, (unsigned long)c.counts[0],
                     (unsigned long)c.counts[1], (unsigned long)c.counts[2],
                     (unsigned long)c.counts[3], c.write_mask);
        }
    }
    report_timing();
}
