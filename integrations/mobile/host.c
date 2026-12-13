/**
 * \file            host.c
 * \brief           Linux real-time adapter to the existing four-wheel SIL.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */
#define _POSIX_C_SOURCE 200809L
#include "host.h"
#include "external.h"
#include "mailbox.h"
#include "mobile.h"
#include "plant.h"
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/random.h>
#include <time.h>

static pthread_mutex_t s_status = PTHREAD_MUTEX_INITIALIZER;
static fb_control_snapshot_t s_sample;
static fb_readings_t s_readings;
static fb_mobile_options_t s_config;
static fb_plant_t s_model;
static pthread_t s_thread;
static bool s_done;
static unsigned s_fault;
static uint64_t s_guard; /* Exclusively owned by the control worker. */

/** \brief           All transport events use Linux monotonic microseconds. */
static uint64_t clock_us(void) {
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t))
        abort();
    return (uint64_t)t.tv_sec * 1000000 + (uint64_t)t.tv_nsec / 1000;
}

/** \brief           Fail closed if the OS cannot provide random words. */
static uint32_t entropy(void) {
    uint32_t value;
    if (getrandom(&value, sizeof value, 0) != sizeof value)
        abort();
    return value;
}

bool fb_snapshot(fb_control_snapshot_t* c, fb_readings_t* r) {
    if (s_config.submit)
        return fb_external_snapshot(c, r);
    pthread_mutex_lock(&s_status);
    *c = s_sample;
    *r = s_readings;
    pthread_mutex_unlock(&s_status);
    uint64_t now = clock_us();
    return c->cycle && now >= c->sample_us && now - c->sample_us < 150000;
}

/** \brief           Keep acquisition age when projecting onto model steps. */
static uint64_t stamp(uint64_t sample, uint64_t end, uint64_t at) {
    return at && at <= end && end - at < sample ? sample - (end - at) : 0;
}

/** \brief           Copy only completed C worker state into the service. */
static void publish(const fb_plant_t* p, uint64_t now, unsigned missed) {
    const fb_controller_t* c = &p->control;
    fb_control_snapshot_t s = {.sample_us = now,
                               .cycle = c->cycle,
                               .session = c->session,
                               .idle_token = c->idle_token,
                               .request_id = c->request_id,
                               .last_seq = c->last_seq,
                               .arm_epoch = c->arm_epoch,
                               .state = c->state,
                               .faults = c->faults,
                               .reason = c->reason,
                               .worst_us = c->worst_us,
                               .channel_mask = c->cfg.channel_mask,
                               .duty_limit = c->duty_limit,
                               .commissioned = c->cfg.commissioned,
                               .disabled = c->disabled,
                               .stationary =
                                   c->quiet_since && c->disabled &&
                                   p->clock_us >= c->quiet_since + 100000,
                               .valid = c->odom_valid ? 15u : 0u,
                               .failed_wheel = c->failed_wheel,
                               .write_mask = c->write_mask,
                               .fault_write_mask = c->fault_write_mask,
                               .off_failed = c->off_failed,
                               .off_failures = c->off_failures,
                               .timing_failed = c->timing_failed,
                               .timing_faults = c->timing_faults,
                               .pose = c->pose,
                               .twist = c->twist,
                               .odom_valid = c->odom_valid,
                               .missed = missed};
    memcpy(s.target, c->target, sizeof s.target);
    memcpy(s.counts, c->counts, sizeof s.counts);
    memcpy(s.measured, c->measured, sizeof s.measured);
    memcpy(s.duty, c->duty, sizeof s.duty);
    fb_readings_t r = p->readings;
    r.imu_us = stamp(now, p->sample_us, r.imu_us);
    r.sonar_us = stamp(now, p->sample_us, r.sonar_us);
    pthread_mutex_lock(&s_status);
    s_sample = s;
    s_readings = r;
    pthread_mutex_unlock(&s_status);
}

/** \brief           Keep live revocation effective after mailbox take. */
static bool revoked(void* ctx) {
    return fb_mailbox_cancelled(ctx) || clock_us() >= s_guard;
}

/** \brief           Independent worker, never wait for a network task. */
static void* control(void* arg) {
    fb_plant_t* p = arg;
    uint64_t next = clock_us();
    uint64_t expires = 0;
    unsigned missed = 0;
    for (;;) {
        next += FB_PERIOD_US;
        struct timespec ts = {(time_t)(next / 1000000),
                              (long)(next % 1000000) * 1000};
        int error;
        do {
            error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        } while (error == EINTR);
        pthread_mutex_lock(&s_status);
        bool done = s_done;
        pthread_mutex_unlock(&s_status);
        fb_mailbox_t m;
        fb_mailbox_take(&m);
        uint64_t now = clock_us();
        if (error || done || now >= next + FB_PERIOD_US) {
            m.revoke = true;
            next = now;
            ++missed;
        }
        s_guard = next + FB_PERIOD_US;
        if (expires && expires < s_guard)
            s_guard = expires;
        if (now >= s_guard)
            m.revoke = true;
        if (m.has_drive || m.has_enable) {
            fb_request_t* r = m.has_drive ? &m.drive : &m.enable;
            expires = r->deadline;
            if (expires < s_guard)
                s_guard = expires;
            if (expires <= now || r->received > now)
                m.revoke = true;
            else {
                /* Age already consumed stays consumed even after a pause. */
                r->received = p->now + FB_PERIOD_US;
                r->deadline = r->received + (expires - now);
            }
        }
        if (m.revoke)
            expires = 0;
        if (p->control.state == FB_RUN) {
            p->invalid = s_fault == 1;
            p->fail_write = s_fault == 2 ? 2 : 0;
            p->off_failure = s_fault == 3;
            p->missed = s_fault == 4;
            p->stalled = s_fault == 5 ? 1 : 0;
        }
        fb_plant_step(p, &m);
        if (p->control.state == FB_IDLE || p->control.state == FB_STOP ||
            p->control.state == FB_FAULT)
            expires = 0;
        publish(p, now, missed);
        if (done || error)
            return NULL;
    }
}

int fb_host_start(unsigned flags, const char* key, unsigned seed, double load,
                  unsigned jitter, unsigned fault) {
    bool ros = flags & 4u;
    s_config =
        (fb_mobile_options_t){.name = ros ? "FishBot ROS" : "FishBot SIL",
                              .mode = ros ? "ros" : "host",
                              .network = flags & 8u ? "LAN" : "loopback",
                              .motion = !(flags & 1u),
                              .mecanum = !(flags & 2u) && !ros,
                              .local = true,
                              .simulated = !(flags & 16u),
                              .key = key,
                              .random = entropy,
                              .navigation = ros && !(flags & 1u)};
    if (ros) {
        s_config.submit = fb_external_submit;
        s_config.navigate = fb_external_navigate;
        s_config.navigating = fb_external_navigating;
    }
    fb_mobile_init(&s_config);
    if (ros)
        return 0;
    fb_plant_init(&s_model, s_config.mecanum, seed);
    s_model.revoked = revoked;
    s_model.load = load;
    s_model.jitter_us = jitter;
    s_model.lose_imu = s_model.lose_sonar = fault == 6;
    s_fault = fault;
    if (!s_config.motion)
        s_model.control.cfg.commissioned = false;
    return pthread_create(&s_thread, NULL, control, &s_model);
}

/** \brief           Revoke all owners before process teardown. */
void fb_host_stop(void) {
    for (unsigned i = 0; i < FB_CLIENTS; ++i)
        fb_mobile_close(i);
    if (!s_config.submit) {
        pthread_mutex_lock(&s_status);
        s_done = true;
        pthread_mutex_unlock(&s_status);
        pthread_join(s_thread, NULL);
    }
}
