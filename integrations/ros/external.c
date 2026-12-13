/**
 * \file            external.c
 * \brief           Feed ROS feedback and intents through one bounded slot.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */
#define _POSIX_C_SOURCE 200809L
#include "external.h"
#include <math.h>
#include <string.h>
#include <time.h>

enum { FB_EMPTY, FB_WITHDRAW, FB_PERMIT, FB_VELOCITY, FB_GOAL };
static fb_ros_feedback_t s_frame;
static fb_request_t s_value;
static int s_action;
static bool s_navigating, s_ready, s_observe, s_visible;
static uint64_t s_quiet;

/** \brief           DDS simulation, Python and this port use the same clock. */
static uint64_t clock_us(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts))
        return 0;
    return (uint64_t)ts.tv_sec * 1000000 + (uint64_t)ts.tv_nsec / 1000;
}

/** \brief           Expire at equality. Never extrapolate through a pause. */
static bool recent(uint64_t sample, uint64_t now, uint32_t budget) {
    return sample && now >= sample && now - sample < budget;
}

void fb_external_open(bool observe) {
    s_observe = observe;
    s_visible = s_navigating = s_ready = false;
    s_frame = (fb_ros_feedback_t){0};
    s_action = FB_EMPTY;
    s_quiet = 0;
}

void fb_external_invalidate(void) {
    s_visible = false;
    s_quiet = 0;
}

bool fb_external_feedback(const fb_ros_feedback_t* sample, size_t size) {
    if (!sample || size != sizeof *sample ||
        (!sample->session_id && (!s_observe || sample->state != FB_FAULT)) ||
        !recent(sample->sample_us, clock_us(), 150000) ||
        sample->sample_us <= s_frame.sample_us || sample->state > FB_FAULT)
        return false;
    uint32_t delta = sample->cycle - s_frame.cycle;
    if (s_frame.sample_us && sample->session_id == s_frame.session_id &&
        (!delta || delta >= UINT32_C(0x80000000)))
        return false;
    bool quiet = sample->state == FB_IDLE && sample->disabled &&
                 sample->idle_token && sample->odom_valid && !sample->faults;
    for (unsigned i = 0; i < 4; ++i)
        quiet = quiet && sample->wheel[i] == 0.;
    if (!quiet)
        s_quiet = 0;
    else if (!s_quiet || sample->session_id != s_frame.session_id ||
             sample->sample_us - s_frame.sample_us >= 50000 ||
             memcmp(sample->counts, s_frame.counts, sizeof sample->counts))
        s_quiet = sample->sample_us;
    s_frame = *sample;
    s_visible = true;
    return true;
}

bool fb_external_snapshot(fb_control_snapshot_t* control,
                          fb_readings_t* sensors) {
    const fb_ros_feedback_t* f = &s_frame;
    uint64_t now = clock_us();
    if (!s_visible || !recent(f->sample_us, now, 150000))
        return false;
    *control = (fb_control_snapshot_t){
        .sample_us = f->sample_us,
        .previous = f->sample_us,
        .session = f->session_id,
        .idle_token = f->idle_token,
        .arm_epoch = f->arm_epoch,
        .request_id = f->request_id,
        .last_seq = f->last_seq,
        .cycle = f->cycle,
        .worst_us = f->worst_us,
        .faults = f->faults,
        .failed_wheel = f->failed_wheel,
        .channel_mask = f->commissioned ? 15u : 0u,
        .write_mask = f->write_mask,
        .fault_write_mask = f->fault_write_mask,
        .off_failures = f->off_failures,
        .timing_faults = f->timing_faults,
        .off_failed = f->off_failed,
        .timing_failed = f->timing_failed,
        .commissioned = f->commissioned,
        .disabled = f->disabled,
        .stationary = s_quiet && f->sample_us - s_quiet >= 100000,
        .odom_valid = f->odom_valid,
        .valid = f->odom_valid ? 15u : 0u,
        .state = (fb_drive_state_t)f->state,
        .reason = (fb_drive_reason_t)f->reason,
        .pose = {f->pose[0], f->pose[1], f->pose[2]},
        .twist = {f->twist[0], f->twist[1], f->twist[2]},
        .imu_fused = f->imu_fused};
    memcpy(control->pose_cov, f->pose_cov, sizeof f->pose_cov);
    memcpy(control->twist_cov, f->twist_cov, sizeof f->twist_cov);
    for (unsigned i = 0; i < 4; ++i) {
        control->counts[i] = f->counts[i];
        control->measured[i] = f->wheel[i];
    }
    *sensors = (fb_readings_t){
        .imu_us = f->imu_us,
        .sonar_us = f->sonar_us,
        .imu_seq = f->imu_seq,
        .sonar_seq = f->sonar_seq,
        .imu_status = recent(f->imu_us, now, 50000) ? f->imu_status : FB_STALE,
        .sonar_status =
            recent(f->sonar_us, now, 250000) ? f->sonar_status : FB_STALE,
        .led_failed = f->led_failed,
        .range_m = f->range_m};
    memcpy(sensors->accel, f->acceleration, sizeof f->acceleration);
    memcpy(sensors->gyro, f->angular, sizeof f->angular);
    return true;
}

bool fb_external_submit(const fb_mailbox_t* mail) {
    if (s_observe)
        return false;
    if (mail->revoke || mail->emergency) {
        s_action = FB_WITHDRAW;
        return true;
    }
    if (!mail->has_enable && !mail->has_drive)
        return true;
    const fb_request_t* r = mail->has_enable ? &mail->enable : &mail->drive;
    uint64_t now = clock_us();
    if (s_navigating || (mail->has_enable && mail->has_drive) ||
        (s_action != FB_EMPTY &&
         !(s_action == FB_VELOCITY && mail->has_drive &&
           r->token == s_value.token && r->seq > s_value.seq)) ||
        !s_frame.commissioned || !recent(s_frame.sample_us, now, 150000) ||
        r->session != s_frame.session_id || r->received < r->source_age_us ||
        !recent(r->received - r->source_age_us, now, 150000) ||
        r->deadline <= now ||
        r->deadline - (r->received - r->source_age_us) != 150000)
        return false;
    s_action = mail->has_enable ? FB_PERMIT : FB_VELOCITY;
    s_value = *r;
    return true;
}

bool fb_external_navigate(bool cancel, double x, double y, double yaw,
                          uint64_t issued) {
    if (s_observe)
        return false;
    if (cancel) {
        s_action = FB_WITHDRAW;
        return true;
    }
    uint64_t now = clock_us();
    if (!recent(issued, now, 150000) || s_navigating || !s_ready ||
        s_action != FB_EMPTY || !isfinite(x) || !isfinite(y) ||
        !isfinite(yaw) || !s_frame.commissioned ||
        !recent(s_frame.sample_us, now, 150000) || s_frame.state != FB_IDLE ||
        !s_frame.disabled || !s_frame.idle_token || s_frame.faults ||
        !s_quiet || s_frame.sample_us - s_quiet < 100000 ||
        s_frame.request_id == UINT64_MAX)
        return false;
    s_action = FB_GOAL;
    s_navigating = true;
    s_value = (fb_request_t){
        .session = s_frame.session_id,
        .token = s_frame.idle_token,
        .seq = now > s_frame.request_id ? now : s_frame.request_id + 1,
        .received = issued,
        .velocity = {x, y, yaw}};
    return true;
}

bool fb_external_navigating(void) {
    return s_navigating;
}

void fb_external_graph(bool ready, bool done) {
    if (done)
        s_navigating = false;
    s_ready = ready;
}

int fb_external_take(uint64_t ids[4], double values[3]) {
    int action = s_action;
    s_action = FB_EMPTY;
    if (action == FB_EMPTY)
        return action;
    if (action == FB_WITHDRAW ||
        !recent(s_value.received - s_value.source_age_us, clock_us(), 150000) ||
        s_value.session != s_frame.session_id) {
        ids[0] = s_frame.session_id;
        return FB_WITHDRAW;
    }
    ids[0] = s_value.session;
    ids[1] = s_value.token;
    ids[2] = s_value.seq;
    ids[3] = s_value.received - s_value.source_age_us;
    values[0] = s_value.velocity.x;
    values[1] = s_value.velocity.y;
    values[2] = s_value.velocity.yaw;
    return action;
}
