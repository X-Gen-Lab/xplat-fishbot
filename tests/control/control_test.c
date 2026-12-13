/**
 * \file            control_test.c
 * \brief           Exercise command age, output gates and feedback limits.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/control.h"
#include "fishbot/sensing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    fb_controller_t c;
    fb_mailbox_t m;
    fb_feedback_t f;
    unsigned fail_at, writes, revoke_at, off_count;
    uint64_t time, cost, first_cost;
    bool refuse_off, first_off_fail;
    uint64_t off_cost;
    unsigned calls, rewind;
} fb_rig_t;

static const fb_calibration_t s_standard = {
    .g = {FB_DIFFERENTIAL, .36, .216, .5, {.0001, .0001, .0001, .0001}},
    /* One-sample test limits isolate the original PI and reversal vectors. */
    .limits = {1, 10, 100, 100, 20000},
    .motor_sign = {-1, 1, -1, 1},
    .encoder_sign = {1, -1, 1, -1},
    .kp = 1,
    .ki = 3,
    .max_duty = .25,
    .max_feedback_mps = 1.5,
    .channel_mask = 15,
    .commissioned = true};

/** \brief           Read the synthetic clock. */
static uint64_t tick(void* v) {
    fb_rig_t* r = v;
    if (r->rewind)
        return r->time + (++r->calls == r->rewind ? 1 : 500);
    return r->time;
}

/** \brief           Cancel at a specific actuator boundary. */
static bool revoked(void* v) {
    fb_rig_t* r = v;
    return r->revoke_at && r->revoke_at == r->writes;
}

/** \brief           Charge simulated time and verify bounded duty. */
static bool write_wheel(void* v, unsigned i, double duty) {
    fb_rig_t* r = v;
    assert(i == r->writes && isfinite(duty) && fabs(duty) <= r->c.cfg.max_duty);
    r->time += !i && r->first_cost ? r->first_cost : r->cost;
    return ++r->writes != r->fail_at;
}

/** \brief           Record the shutdown request and optional failure. */
static bool off(void* v) {
    fb_rig_t* r = v;
    ++r->off_count;
    r->time += r->off_cost;
    bool fail = r->first_off_fail;
    r->first_off_fail = false;
    return !r->refuse_off && !fail;
}

/** \brief           Run one cycle and verify inactive PI state. */
static void step(fb_rig_t* r) {
    fb_actuator_t a = {r, tick, revoked, write_wheel, off};
    r->writes = 0;
    r->time = r->f.end;
    fb_control_step(&r->c, &r->f, &r->m, &a);
    r->m.has_enable = r->m.has_drive = r->m.revoke = false;
    r->f.release += FB_PERIOD_US;
    r->f.start += FB_PERIOD_US;
    r->f.end += FB_PERIOD_US;
    if (r->c.state != FB_RUN) {
        for (unsigned i = 0; i < 4; ++i)
            assert(!r->c.duty[i] && !r->c.integral[i]);
        assert(!r->c.arm_epoch || r->c.state == FB_ARMED);
    }
}

/** \brief           Advance the synthetic control clock. */
static void wait_steps(fb_rig_t* r, int n) {
    while (n-- > 0)
        step(r);
}

/** \brief           Establish a fresh counter baseline and quiet interval. */
static void start(fb_rig_t* r, bool commissioned) {
    *r = (fb_rig_t){
        .m.session = 42,
        .f = {
            .valid = 15, .release = 1000000, .start = 1000100, .end = 1000200}};
    fb_calibration_t g = s_standard;
    g.commissioned = commissioned;
    fb_control_init(&r->c, &g);
    wait_steps(r, 12);
    assert(r->c.state == FB_IDLE && r->c.disabled);
}

/** \brief           Build a request in the active session. */
static fb_request_t make(fb_rig_t* r, uint64_t key, double vx) {
    return (fb_request_t){r->m.session,
                          key,
                          r->c.last_seq + 1,
                          r->f.end,
                          r->f.end + FB_MAX_TTL_US,
                          {vx, 0, 0},
                          0};
}

/** \brief           Enable only after the zero-velocity handshake. */
static void arm(fb_rig_t* r) {
    start(r, true);
    r->m.enable = make(r, r->c.idle_token, 0);
    r->m.has_enable = true;
    step(r);
    assert(r->c.state == FB_ARMED && !r->c.idle_token && r->c.arm_epoch);
}

/** \brief           Stage one velocity request in the current epoch. */
static void send(fb_rig_t* r, double vx) {
    r->m.drive = make(r, r->c.arm_epoch, vx);
    r->m.has_drive = true;
}

/** \brief           An ARM ceiling never expands PI output or survives STOP. */
static void duty_ceiling(void) {
    fb_rig_t r;
    start(&r, true);
    r.m.has_enable = true;
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.arm_duty_pct = 7;
    step(&r);
    assert(r.c.state == FB_ARMED && r.c.duty_limit == .07 && !r.writes);
    r.m.arm_duty_pct = 25;
    send(&r, .3);
    step(&r);
    assert(r.c.state == FB_RUN && r.c.duty_limit == .07 && r.writes == 4);
    for (int i = 0; i < 4; ++i)
        assert(fabs(r.c.duty[i]) == .07 && fabs(r.c.integral[i]) <= .07);
    r.m.revoke = true;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.disabled && r.c.duty_limit == .25);
    start(&r, true);
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.has_enable = true;
    r.m.arm_duty_pct = 26;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && r.c.disabled && !r.writes);
    start(&r, false);
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.has_enable = true;
    r.m.arm_duty_pct = 1;
    step(&r);
    assert(r.c.state == FB_IDLE && !r.c.arm_epoch && !r.writes);
}

/** \brief           Check command age, overflow and expiry equality. */
static void windows(void) {
    fb_request_t r = {0};
    for (uint64_t age = 249999; age <= 250001; ++age) {
        bool ok = fb_command_window(&r, 100, 100 + age, 500, 0, 900);
        assert(ok == (age == 249999));
        if (ok)
            assert(r.deadline == 901);
    }
    assert(!fb_command_window(&r, 101, 100, 250, 0, 23));
    assert(!fb_command_window(&r, 100, 100, 250, 250000, 23));
    assert(!fb_command_window(&r, 100, 100, 0, 0, 23));
    assert(!fb_command_window(&r, 100, 100, 250, 0, UINT64_MAX));
    assert(fb_command_window(&r, 100, 5100, 10, 4000, 23000) &&
           r.deadline == 24000);
    assert(fb_manual_drive_window(&r, 100, 500099) &&
           r.source_age_us == 499999 && r.deadline == 500100);
    assert(!fb_manual_drive_window(&r, 100, 500100) && !r.deadline);
    assert(!fb_manual_drive_window(&r, 100, 99) && !r.deadline);
    assert(!fb_manual_drive_window(&r, 0, 1) && !r.deadline);
    assert(fb_manual_drive_window(&r, UINT64_MAX - 500000, UINT64_MAX - 1) &&
           r.deadline == UINT64_MAX);
    assert(!fb_manual_drive_window(&r, UINT64_MAX - 499999, UINT64_MAX - 1) &&
           !r.deadline);
    puts("PASS T03 source age, uncertainty, overflow and exact TTL boundary");
}

/** \brief           Check that a wrapped clock cannot retain permission. */
static void wrap(void) {
    fb_rig_t r;
    start(&r, true);
    r.f.release = UINT64_MAX - 4999;
    r.f.start = r.f.release + 100;
    r.f.end = r.f.start + 100;
    r.c.prev_release = r.f.release - FB_PERIOD_US;
    r.c.previous = r.f.end - FB_PERIOD_US;
    step(&r);
    assert(r.c.state == FB_IDLE);
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_TIMING && r.c.disabled);
    puts("PASS monotonic clock wrap latches a timing fault");
}

/** \brief           Reject invalid authorization and old commands. */
static void permission(void) {
    fb_rig_t r;
    start(&r, false);
    assert(!r.c.idle_token);
    r.m.enable = make(&r, 1, 0);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE);
    start(&r, true);
    r.m.enable = make(&r, r.c.idle_token, .1);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_IDLE);
    arm(&r);
    wait_steps(&r, 25);
    assert(r.c.state == FB_STOP && r.c.reason == FB_EXPIRED);
    arm(&r);
    send(&r, .1);
    step(&r);
    assert(r.c.state == FB_RUN && r.c.duty[0] < 0 && r.c.duty[1] > 0);
    wait_steps(&r, 24);
    assert(r.c.state == FB_RUN);
    send(&r, .1);
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_EXPIRED);
    arm(&r);
    send(&r, .1);
    step(&r);
    r.m.has_drive = true;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && r.c.state == FB_STOP);
    arm(&r);
    send(&r, NAN);
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && r.c.state == FB_STOP);
    arm(&r);
    send(&r, .1);
    r.m.revoke = true;
    step(&r);
    assert(r.c.reason == FB_REVOKED && !r.writes);
    arm(&r);
    send(&r, .1);
    r.m.drive.session++;
    step(&r);
    assert(r.c.state == FB_STOP);
    arm(&r);
    send(&r, .1);
    r.m.drive.token++;
    step(&r);
    assert(r.c.state == FB_STOP);
    arm(&r);
    send(&r, .1);
    r.m.drive.received++;
    step(&r);
    assert(r.c.state == FB_STOP);
    arm(&r);
    send(&r, .5);
    step(&r);
    assert(r.c.integral[0] == 0 && r.c.duty[1] == .25);
    assert(!fb_control_retune(&r.c, NAN, 2));
    assert(!fb_control_retune(&r.c, 95, 2));
    assert(fb_control_retune(&r.c, .4, 0));
    step(&r);
    assert(r.c.duty[1] == .25);
    send(&r, -.1);
    step(&r);
    assert(!r.c.duty[1]);
    for (int j = 0; j < 5; ++j) {
        r.f.count[1] -= 5;
        step(&r);
        assert(!r.c.duty[1] && !r.c.integral[1]);
    }
    wait_steps(&r, 4);
    assert(!r.c.duty[1]);
    step(&r);
    assert(r.c.duty[1] < 0);
    arm(&r);
    send(&r, .04);
    wait_steps(&r, 20);
    send(&r, .04);
    wait_steps(&r, 10);
    assert(r.c.reason == FB_STALLED && r.c.disabled);
    arm(&r);
    send(&r, .1);
    r.m.drive.received -= 15000;
    r.m.drive.deadline -= 15000;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    arm(&r);
    send(&r, .1);
    r.m.drive.source_age_us = 15000;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    puts("PASS T03/T07 permission, explicit zero, ttl, duplicate, NaN, "
         "priority, PI and reversal");
}

/** \brief           Exercise sample, timing and actuator faults. */
static void failures(void) {
    fb_rig_t r;
    for (unsigned i = 1; i <= 4; ++i) {
        arm(&r);
        r.fail_at = i;
        send(&r, .1);
        step(&r);
        assert(r.c.state == FB_FAULT && r.c.reason == FB_WRITE_FAILED &&
               r.c.failed_wheel == i);
        assert(r.c.disabled && r.writes == i &&
               r.c.write_mask == (1u << (i - 1)) - 1u);
        r.m.emergency = true;
        step(&r);
        assert(r.c.reason == FB_WRITE_FAILED && !r.writes);
        arm(&r);
        r.revoke_at = i;
        send(&r, .1);
        step(&r);
        assert(r.c.disabled && r.writes == i && r.c.state == FB_STOP);
    }
    arm(&r);
    r.cost = 3000;
    send(&r, .1);
    step(&r);
    assert(r.c.reason == FB_TIMING && r.c.disabled);
    arm(&r);
    r.cost = 200;
    send(&r, .1);
    r.m.drive.deadline = r.f.end + 600;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_EXPIRED && r.writes == 3);
    arm(&r);
    r.refuse_off = true;
    r.m.revoke = true;
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_OFF_FAILED &&
           !r.c.disabled);
    arm(&r);
    for (unsigned mask = 0; mask < 15; ++mask) {
        arm(&r);
        r.f.valid = mask;
        step(&r);
        assert(r.c.reason == FB_BAD_SAMPLE && !r.c.odom_valid && r.c.disabled);
        unsigned failed = mask == 14   ? 1
                          : mask == 13 ? 2
                          : mask == 11 ? 3
                          : mask == 7  ? 4
                                       : 0;
        assert(r.c.failed_wheel == failed);
        r.f.valid = 15;
        step(&r);
        assert(r.c.failed_wheel == failed && r.c.reason == FB_BAD_SAMPLE);
    }
    arm(&r);
    r.f.valid = 7;
    step(&r);
    assert(r.c.reason == FB_BAD_SAMPLE && !r.c.odom_valid);
    arm(&r);
    r.f.count[1] += 10000;
    step(&r);
    assert(r.c.reason == FB_BAD_SAMPLE && r.c.pose.x == 0);
    assert(r.c.failed_wheel == 2);
    arm(&r);
    r.f.count[1] += 10000;
    r.f.count[3] += 10000;
    step(&r);
    assert(!r.c.failed_wheel && r.c.reason == FB_BAD_SAMPLE);
    arm(&r);
    r.f.missed = true;
    send(&r, .1);
    step(&r);
    assert(r.c.reason == FB_TIMING && !r.writes && r.c.disabled);
    arm(&r);
    r.f.start = r.f.release - 1;
    step(&r);
    assert(r.c.reason == FB_TIMING);
    arm(&r);
    r.f.end += 15000;
    step(&r);
    assert(r.c.reason == FB_TIMING);
    arm(&r);
    r.m.emergency = true;
    send(&r, .1);
    step(&r);
    assert(!r.writes && r.c.reason == FB_ESTOP);
    arm(&r);
    send(&r, .1);
    wait_steps(&r, 20);
    send(&r, .1);
    wait_steps(&r, 10);
    assert(r.c.reason == FB_STALLED && r.c.failed_wheel == 1);
    arm(&r);
    r.m.revoke = true;
    step(&r);
    for (int i = 0; i < 100; ++i) {
        r.f.count[0]++;
        step(&r);
    }
    assert(r.c.reason == FB_STOP_TIMEOUT);
    arm(&r);
    r.f.count[0]--;
    r.f.count[1]++;
    step(&r);
    assert(fabs(r.c.measured[0] + .01) < 1e-9 &&
           fabs(r.c.measured[1] + .01) < 1e-9);
    r.f.count[0]++;
    r.f.count[1]--;
    step(&r);
    assert(fabs(r.c.measured[0] - .01) < 1e-9);
    puts("PASS T04/T05 four commit failures, cancellation, stop, fault latch, "
         "rollover, missing sample");
}

/** \brief           Exercise within-cycle clock, request and stop invariants.
 */
static void monotonic(void) {
    fb_rig_t r;
    for (unsigned i = 2; i <= 6; ++i) {
        arm(&r);
        r.rewind = i;
        send(&r, .1);
        step(&r);
        assert(r.c.reason == FB_TIMING && r.c.disabled &&
               r.writes == (i > 4 ? 4 : i - 1));
    }
    arm(&r);
    for (unsigned i = 0; i < 125; ++i) {
        r.m.revoke = true;
        step(&r);
        assert(r.c.state == FB_STOP && r.c.disabled);
    }
    step(&r);
    assert(r.c.state == FB_IDLE && r.c.idle_token);
    arm(&r);
    for (unsigned i = 0; i < 600 && r.c.state != FB_FAULT; ++i) {
        send(&r, i % 25 == 24 ? -.1 : .1);
        step(&r);
    }
    assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
    arm(&r);
    for (unsigned i = 0; i < 15; ++i) {
        send(&r, .1);
        step(&r);
    }
    send(&r, .1);
    r.m.drive.received -= 100000;
    r.m.drive.deadline -= 100000;
    step(&r);
    assert(r.c.state == FB_STOP && r.c.reason == FB_BAD_COMMAND);
    arm(&r);
    assert(fb_control_retune(&r.c, 1, 0));
    send(&r, .1);
    step(&r);
    assert(fb_control_retune(&r.c, 2, 0));
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 4; ++i)
            r.f.count[i] += 5 * s_standard.encoder_sign[i];
        step(&r);
        assert(fabs(r.c.duty[1]) < 1e-12);
        assert(fb_control_retune(&r.c, j < 1 ? 2 : 3, 0));
    }
    puts("PASS commit clock, held revoke, interrupted stall and receipt order");
}

/** \brief           Run sustained feedback and disconnection scenarios. */
static void endurance(void) {
    fb_rig_t r;
    arm(&r);
    for (int i = 0; i < 180000; ++i) {
        if (i % 5 == 0)
            send(&r, .1);
        for (int j = 0; j < 4; ++j)
            r.f.count[j] += 10 * s_standard.encoder_sign[j];
        step(&r);
        assert(r.c.state == FB_RUN && r.writes == 4);
    }
    assert(fabs(r.c.pose.x - 180.) < 1e-6);
    puts("PASS T06 synthetic 180000 cycles, 720000 writes, 180 m feedback "
         "(virtual time)");
    for (int i = 0; i < 100; ++i) {
        fb_request_t old = r.m.drive;
        ++r.m.session;
        r.m.has_drive = true;
        step(&r);
        assert(r.c.state == FB_STOP && !r.writes);
        wait_steps(&r, 12);
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.has_enable = true;
        step(&r);
        assert(r.c.state == FB_ARMED);
        r.m.drive = old;
        r.m.has_drive = true;
        step(&r);
        assert(r.c.state == FB_STOP && !r.writes);
        wait_steps(&r, 12);
        r.m.enable.seq++;
        r.m.enable.received = r.f.end;
        r.m.enable.deadline = r.f.end + FB_MAX_TTL_US;
        r.m.has_enable = true;
        step(&r);
        assert(r.c.state == FB_IDLE && !r.writes);
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.enable.seq = 3;
        r.m.has_enable = true;
        step(&r);
        send(&r, .1);
        step(&r);
        assert(r.c.state == FB_RUN);
    }
    puts("PASS T09 100 synthetic disconnects, delayed enable and replay "
         "rejected");
}

/** \brief           Verify both IMU layouts and range quality. */
static void sensors(void) {
    fb_readings_t out = {0};
    uint8_t mpu[14] = {0x40, 0, 0xc0, 0, 0, 0, 0, 0, 0, 131};
    uint8_t st[12] = {0xff, 0xff, 0, 0, 0, 0, 0, 0x40};
    assert(fb_six_axis(FB_MPU6050, mpu, 14, &out) &&
           fabs(out.accel[1] + 9.80665) < .001);
    assert(fabs(out.gyro[0] - .0174533) < .00001);
    assert(fb_six_axis(FB_LSM6DS3TR_C, st, 12, &out) && out.accel[0] > 9.79 &&
           out.gyro[0] < 0);
    assert(!fb_six_axis(FB_UNKNOWN_IMU, st, 12, &out) &&
           !fb_six_axis(FB_MPU6050, st, 12, &out));
    assert(fb_echo_range(0, &out.range_m) == FB_NO_ECHO && isnan(out.range_m));
    assert(fb_echo_range(25000, &out.range_m) == FB_OUT_OF_RANGE);
    assert(fb_echo_range(5831, &out.range_m) == FB_SAMPLE_OK &&
           fabs(out.range_m - 1) < .001);
    assert(fb_sample_status(FB_SAMPLE_OK, 100, 50099, 50000) == FB_SAMPLE_OK);
    assert(fb_sample_status(FB_SAMPLE_OK, 100, 50100, 50000) == FB_STALE);
    puts("PASS M4 sensor scale, endianness, invalid identity, missing echo and "
         "age");
}

/** \brief           Preserve shutdown history even after a successful retry. */
static void shutdown_history(void) {
    fb_rig_t r;
    arm(&r);
    r.fail_at = r.revoke_at = 3;
    r.first_off_fail = true;
    r.off_cost = 10000;
    send(&r, .1);
    step(&r);
    assert(r.c.reason == FB_WRITE_FAILED && r.c.failed_wheel == 3);
    assert(r.c.disabled && r.c.off_failed && r.c.off_failures == 1);
    assert(r.c.fault_write_mask == 3 && !r.c.arm_epoch);
    assert(r.c.timing_failed && r.c.timing_faults == 1 && !r.c.odom_valid);
    r.off_cost = 0;
    r.refuse_off = true;
    wait_steps(&r, 2);
    assert(r.c.off_failed && !r.c.disabled && r.c.off_failures == 3);
    r.refuse_off = false;
    step(&r);
    assert(!r.c.off_failed && r.c.disabled && r.c.off_failures == 3);
    assert(!r.c.write_mask && r.c.fault_write_mask == 3 && r.c.faults == 1);
    r.c.off_failures = UINT32_MAX;
    r.refuse_off = true;
    step(&r);
    assert(r.c.off_failures == UINT32_MAX && r.c.reason == FB_WRITE_FAILED);
    arm(&r);
    r.f.missed = r.refuse_off = true;
    step(&r);
    assert(r.c.reason == FB_TIMING && r.c.off_failures == 1 && !r.c.disabled);
    puts("PASS first cause, secondary off, late retry and saturated history");
}

/** \brief           Count only samples after zero, including 5/15 ms gaps. */
static void quiet_feedback(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        fb_rig_t r;
        arm(&r);
        send(&r, sign * .1);
        step(&r);
        r.cost = 2300;
        send(&r, -sign * .1);
        step(&r);
        uint64_t zero = r.time;
        r.cost = 1;
        for (int j = 0; j < 5; ++j) {
            if (j == 1) {
                r.f.start += 5000;
                r.f.end += 5000;
            }
            if (j == 2) {
                r.f.start -= 5000;
                r.f.end -= 5000;
            }
            step(&r);
            assert(!r.c.duty[3]);
        }
        step(&r);
        assert(r.time - zero >= 50000 && r.c.quiet_us[3] == 50000);
        assert(r.c.state == FB_RUN && r.c.duty[3] * sign < 0);
        send(&r, sign * .1);
        step(&r);
        send(&r, -sign * .1);
        step(&r);
        assert(r.c.duty[3] * sign < 0);
        send(&r, sign * .1);
        step(&r);
        r.f.valid = 7;
        step(&r);
        assert(r.c.reason == FB_BAD_SAMPLE && !r.c.arm_epoch);
    }
    puts("PASS reversal after full quiet interval, jitter and feedback loss");
}

/** \brief           Include late legal samples and the shutdown callback. */
static void stall_budget(void) {
    for (unsigned jitter = 0; jitter <= 5000; jitter += 1000) {
        fb_rig_t r;
        arm(&r);
        r.cost = 1;
        r.off_cost = 3500;
        uint64_t first = r.f.end + r.cost;
        for (unsigned i = 0; i <= 30 && r.c.state != FB_FAULT; ++i) {
            if (i == 29) {
                r.f.start += jitter;
                r.f.end += jitter;
            }
            send(&r, .05);
            step(&r);
        }
        assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED);
        assert(r.c.disabled && !r.c.arm_epoch && !r.c.write_mask);
        assert(!r.c.timing_faults && r.time - first <= 300000);
    }
    fb_rig_t r;
    arm(&r);
    uint64_t held = 0;
    for (int pulse = 0; pulse < 40; ++pulse) {
        r.cost = 1;
        send(&r, .05);
        step(&r);
        if (r.c.state != FB_RUN)
            break;
        uint64_t committed = r.time;
        r.cost = 2449;
        send(&r, 0);
        step(&r);
        held += r.time - committed;
        assert(r.c.state == FB_RUN && !r.c.duty[3]);
        assert(r.c.stall_us[3] == held && held <= 300000);
    }
    assert(r.c.disabled && r.c.reason == FB_STALLED && !r.c.timing_faults);
    arm(&r);
    r.first_cost = 9750;
    r.cost = 1;
    held = 0;
    for (int pulse = 0; pulse < 40; ++pulse) {
        send(&r, .05);
        step(&r);
        if (r.c.state != FB_RUN)
            break;
        send(&r, 0);
        step(&r);
        held += FB_PERIOD_US;
        assert(r.c.stall_us[0] == held && held <= 300000);
        assert(r.c.stall_distance[0] >= r.c.cfg.g.meters_per_count[0]);
    }
    assert(r.c.disabled && r.c.reason == FB_STALLED && !r.c.timing_faults);
    puts("PASS observable stall budget with jitter and delayed zero writes");
}

/** \brief           Only a mobile owner can use the local manual profile. */
static void local_manual(void) {
    fb_rig_t r;
    start(&r, false);
    fb_calibration_t cfg = s_standard;
    cfg.commissioned = false;
    cfg.local_manual = true;
    cfg.manual_min_mv = FB_SUPPLY_MIN_MV;
    fb_control_init(&r.c, &cfg);
    assert(r.c.state == FB_FAULT);
    cfg.g.type = FB_MECANUM_X;
    cfg.max_duty = 1;
    cfg.channel_mask = 1;
    fb_control_init(&r.c, &cfg);
    assert(r.c.state == FB_FAULT);
    cfg.channel_mask = 15;
    cfg.manual_min_mv = 0;
    fb_control_init(&r.c, &cfg);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_BAD_CONFIG);
    cfg.manual_min_mv = FB_SUPPLY_MIN_MV;
    fb_control_init(&r.c, &cfg);
    wait_steps(&r, 12);
    assert(r.c.state == FB_IDLE && !r.c.idle_token && !r.writes);
    r.m.mobile = true;
    r.f.supply_mv = 4870;
    ++r.m.session;
    r.m.revoke = true;
    wait_steps(&r, 12);
    assert(!r.c.idle_token && !r.writes);
    r.f.supply_mv = 11700;
    r.f.supply_ready = true;
    ++r.m.session;
    r.m.revoke = true;
    wait_steps(&r, 12);
    assert(r.c.idle_token && !r.c.cfg.commissioned && r.c.disabled);
    r.m.arm_duty_pct = 100;
    r.m.enable = make(&r, r.c.idle_token, 0);
    r.m.has_enable = true;
    step(&r);
    assert(r.c.state == FB_ARMED && !r.writes && r.c.duty_limit == 1);
    send(&r, .1);
    step(&r);
    assert(r.c.state == FB_RUN && r.writes == 4);
    r.m.mobile = false;
    send(&r, .1);
    step(&r);
    assert(!r.writes && r.c.disabled && !r.c.arm_epoch);
    puts("PASS local manual permission follows the mobile mailbox owner");
}

/** \brief           Fixed responses with real 100 Hz supervision. */
static void manual_start(fb_rig_t* r, unsigned limit) {
    start(r, false);
    fb_calibration_t cfg = s_standard;
    cfg.commissioned = false;
    cfg.local_manual = true;
    cfg.manual_min_mv = FB_SUPPLY_MIN_MV;
    cfg.g.type = FB_MECANUM_X;
    cfg.kp = 2;
    cfg.ki = 0;
    cfg.max_duty = 1;
    r->m.mobile = true;
    r->f.supply_mv = 11700;
    r->f.supply_ready = true;
    fb_control_init(&r->c, &cfg);
    wait_steps(r, 12);
    r->m.arm_duty_pct = limit;
    r->m.enable = make(r, r->c.idle_token, 0);
    r->m.has_enable = true;
    step(r);
    assert(!r->writes && r->c.state == FB_ARMED);
}

/** \brief           Contradictory ready flags cannot authorize a low bus. */
static void manual_power(void) {
    fb_rig_t r;
    manual_start(&r, 100);
    r.f.supply_mv = FB_SUPPLY_MIN_MV;
    send(&r, .1);
    step(&r);
    assert(r.c.state == FB_RUN && r.writes == 4);
    --r.f.supply_mv;
    send(&r, .1);
    step(&r);
    assert(r.f.supply_ready && r.c.disabled && !r.c.arm_epoch && !r.writes);
    ++r.f.supply_mv;
    step(&r);
    assert(r.c.disabled && !r.c.arm_epoch && !r.writes);
    puts("PASS local undervoltage overrides ready, no replay after recovery");
}

/** \brief           Five hundred milliseconds belongs only to manual DRIVE. */
static void manual_deadline(void) {
    fb_rig_t r;
    manual_start(&r, 100);
    send(&r, .1);
    r.m.drive.deadline = r.f.end + 500000;
    step(&r);
    assert(r.c.state == FB_RUN && r.writes == 4);
    wait_steps(&r, 49);
    assert(r.c.state == FB_RUN && r.writes == 4);
    step(&r);
    assert(r.c.reason == FB_EXPIRED && r.c.disabled && !r.writes);
    manual_start(&r, 100);
    send(&r, .1);
    r.m.drive.deadline = r.f.end + 500001;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    manual_start(&r, 100);
    wait_steps(&r, 2);
    send(&r, .1);
    r.m.drive.source_age_us = 10000;
    r.m.drive.deadline = r.f.end + 490001;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    arm(&r);
    send(&r, .1);
    r.m.drive.deadline = r.f.end + 250001;
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.writes);
    puts("PASS manual DRIVE 490/500ms, overlength, source age and isolation");
}

/** \brief           Neutral retains authority but never extends a stale drive.
 */
static void manual_neutral(void) {
    fb_rig_t r;
    manual_start(&r, 100);
    uint64_t epoch = r.c.arm_epoch;
    send(&r, .2);
    step(&r);
    assert(r.writes == 4 && r.c.target[0] > 0);
    for (unsigned n = 0; n < 610; ++n) {
        send(&r, 0);
        step(&r);
        assert(r.c.state == FB_RUN && r.c.arm_epoch == epoch && r.c.disabled &&
               !r.writes && !r.c.write_mask && !r.c.target[0] && !r.c.duty[0]);
    }
    send(&r, .2);
    step(&r);
    assert(r.writes == 4 && r.c.target[0] > 0 && r.c.arm_epoch == epoch);
    send(&r, 0);
    step(&r);
    wait_steps(&r, FB_MAX_TTL_US / FB_PERIOD_US);
    assert(r.c.disabled && !r.c.arm_epoch && r.c.reason == FB_EXPIRED);
    puts("PASS manual neutral, same epoch restart, deadline after heartbeat "
         "loss");
}

/** \brief           Quantized PWM, continuous elapsed time and wheel locality.
 */
static void manual_stall(void) {
    fb_rig_t r;
    manual_start(&r, 100);
    for (unsigned k = 0; k < 450; ++k) {
        send(&r, k < 220 ? .25 : .2509);
        step(&r);
        assert(r.c.state == FB_RUN && !r.c.high_us[0] &&
               (unsigned)(fabs(r.c.duty[0]) * 500) == 250);
    }
    for (int j = 0; j < 2; ++j) {
        for (int k = 0; k < 200; ++k) {
            send(&r, .251);
            step(&r);
            assert(r.c.state == FB_RUN &&
                   r.c.high_us[0] == (unsigned)k * 10000);
        }
        if (!j) {
            /* Reset with one sample below threshold before two seconds. */
            for (int i = 0; i < 4; ++i)
                r.f.count[i] += r.c.cfg.encoder_sign[i];
            send(&r, .25);
            step(&r);
            assert(r.c.state == FB_RUN && !r.c.high_us[0]);
        }
    }
    for (int i = 0; i < 4; ++i)
        if (i != 1)
            r.f.count[i] += r.c.cfg.encoder_sign[i];
    send(&r, .251);
    step(&r);
    assert(r.c.state == FB_FAULT && r.c.reason == FB_STALLED &&
           r.c.failed_wheel == 2 && r.c.stall.driven_us == 2000000 &&
           r.c.stall.supply_mv == 11700 && r.c.disabled && !r.writes);
    step(&r);
    assert(r.c.stall.driven_us == 2000000 && !r.c.high_us[1]);
    manual_start(&r, 100);
    for (unsigned k = 0; k < 370; ++k) {
        send(&r, k == 167 ? -.25 : -.3);
        step(&r);
        assert(r.c.high_us[0] == (k < 167    ? k
                                  : k <= 168 ? 0
                                             : k - 168) *
                                     10000);
        if (k == 367)
            break;
        assert(r.c.state == FB_RUN);
    }
    r.f.supply_ready = false;
    send(&r, -.3);
    step(&r);
    assert(r.c.disabled && !r.writes && !r.c.arm_epoch && !r.c.faults);
    manual_start(&r, 17);
    r.c.cfg.ff_offset = .2;
    r.c.cfg.ff_blend_mps = .02;
    r.c.cfg.ff_quadratic = 1;
    for (unsigned k = 0; k < 250; ++k) {
        send(&r, .03);
        step(&r);
        assert(r.c.state == FB_RUN && fabs(r.c.duty[0]) <= .17);
    }
    assert(fabs(r.c.duty[0]) == .17);
    ++r.f.count[0];
    send(&r, .03);
    step(&r);
    assert(fabs(r.c.duty[0]) == .17 && fabs(r.c.duty[1]) == .17);
    puts("PASS manual 250/251 ticks, exact 2s, independent reset, "
         "feedforward cap and power loss");
}

/** \brief           Symmetric compensation, no jump at zero or retune. */
static void feedforward_test(void) {
    fb_rig_t r;
    for (int sign = -1; sign <= 1; sign += 2) {
        manual_start(&r, 100);
        r.c.cfg.ff_offset = .2;
        r.c.cfg.ff_blend_mps = .02;
        r.c.cfg.ff_quadratic = 1.;
        send(&r, sign * .001);
        step(&r);
        assert(fabs(r.c.duty[1] - sign * .012001) < 1e-10);
        send(&r, sign * .08);
        step(&r);
        double before = r.c.duty[1];
        assert(fabs(before - sign * .3664) < 1e-10);
        assert(fb_control_retune(&r.c, 1.5, 0));
        send(&r, sign * .08);
        step(&r);
        assert(fabs(before - r.c.duty[1]) < 1e-10);
        send(&r, 0);
        step(&r);
        assert(!r.c.duty[1] && !r.c.integral[1]);
        r.m.revoke = true;
        step(&r);
        assert(r.c.disabled && !r.c.arm_epoch);
    }
    fb_calibration_t cfg = s_standard;
    cfg.ff_offset = .1;
    cfg.ff_blend_mps = .01;
    fb_control_init(&r.c, &cfg);
    assert(r.c.reason == FB_BAD_CONFIG);
    cfg = r.c.cfg;
    cfg.g.type = FB_MECANUM_X;
    cfg.commissioned = false;
    cfg.local_manual = true;
    cfg.manual_min_mv = FB_SUPPLY_MIN_MV;
    cfg.ff_quadratic = 100;
    fb_control_init(&r.c, &cfg);
    assert(r.c.reason == FB_BAD_CONFIG);
    puts("PASS continuous manual feedforward, retune, zero and profile guard");
}

/** \brief           Local gains are complete and owned by one ARM epoch. */
static void pid_test(void) {
    fb_rig_t r;
    const fb_pid_t p[] = {{0, 0, 0},   {50, 0, 0},    {400, 1600, 30},
                          {0, 100, 1}, {401, 100, 1}, {50, 1601, 0},
                          {50, 1, 31}, {49, 0, 1}};
    for (unsigned j = 0; j < sizeof p / sizeof p[0]; ++j) {
        start(&r, false);
        fb_calibration_t g = s_standard;
        g.local_manual = true;
        g.manual_min_mv = FB_SUPPLY_MIN_MV;
        g.commissioned = false;
        g.g.type = FB_MECANUM_X;
        g.manual_pid = (fb_pid_t){360, 1200, 10};
        g.max_duty = 1;
        g.ff_offset = .222;
        g.ff_blend_mps = .02;
        g.ff_quadratic = 1;
        r.m.mobile = true;
        r.f.supply_ready = true;
        r.f.supply_mv = 11600;
        fb_control_init(&r.c, &g);
        wait_steps(&r, 12);
        r.m.arm_pid = p[j];
        r.m.arm_duty_pct = 50;
        r.m.enable = make(&r, r.c.idle_token, 0);
        r.m.has_enable = true;
        step(&r);
        assert(!r.writes && !r.c.filtered[0] && !r.c.slope[0]);
        if (j >= 3) {
            assert(!r.c.arm_epoch && r.c.reason == FB_BAD_COMMAND);
            continue;
        }
        assert(r.c.state == FB_ARMED && !fb_control_retune(&r.c, 1, 2));
        fb_pid_t active = j ? p[j] : g.manual_pid;
        r.m.arm_pid = p[1];
        send(&r, .1);
        step(&r);
        assert(r.c.pid.kp100 == active.kp100 && r.c.pid.ki100 == active.ki100 &&
               r.c.pid.kd1000 == active.kd1000 && !r.c.slope[0]);
        assert(fabs(r.c.duty[0]) <= .50 && r.c.duty[0] < 0);
        r.f.count[0] += 4;
        send(&r, .1);
        step(&r);
        assert(fabs(r.c.measured[0] - .04) < 1e-9 && r.c.slope[0] > 0 &&
               r.c.filtered[0] < r.c.measured[0] && !r.c.slope[1]);
        send(&r, 0);
        step(&r);
        assert(!r.c.filtered[0] && !r.c.slope[0] && !r.c.duty[0]);
        r.m.revoke = true;
        step(&r);
        assert(!r.c.pid.kp100 && r.c.disabled && !r.c.arm_epoch);
    }
    start(&r, true);
    r.m.has_enable = true;
    r.m.arm_pid = p[1];
    r.m.enable = make(&r, r.c.idle_token, 0);
    step(&r);
    assert(r.c.reason == FB_BAD_COMMAND && !r.c.arm_epoch);
    puts("PASS local PID bounds, epoch, raw feedback, zero, release and "
         "isolation");
}

/** \brief           Verify D on feedback with sufficient PWM headroom. */
static void damping(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        for (unsigned d = 0; d <= 30; d += 10) {
            fb_rig_t r;
            start(&r, false);
            fb_calibration_t g = s_standard;
            g.commissioned = false;
            g.local_manual = true;
            g.manual_min_mv = FB_SUPPLY_MIN_MV;
            g.g.type = FB_MECANUM_X;
            g.manual_pid = (fb_pid_t){360, 1200, 10};
            g.max_duty = 1;
            g.ff_offset = .222;
            g.ff_blend_mps = .02;
            g.ff_quadratic = 1;
            r.m.mobile = r.f.supply_ready = true;
            r.f.supply_mv = 11600;
            fb_control_init(&r.c, &g);
            wait_steps(&r, 12);
            r.m.arm_pid = (fb_pid_t){360, 1200, d};
            r.m.arm_duty_pct = 100;
            r.m.enable = make(&r, r.c.idle_token, 0);
            r.m.has_enable = true;
            step(&r);
            send(&r, sign * .1);
            step(&r);
            for (int i = 0; i < 4; i++) {
                assert(!r.c.slope[i] &&
                       fabs(r.c.duty[i] * g.motor_sign[i] * sign - .604) <
                           1e-10);
                r.f.count[i] += g.encoder_sign[i] * sign * 4;
            }
            send(&r, sign * .1);
            step(&r);
            double want = .5501384615384615 - d * .001 * .3846153846153846;
            for (int i = 0; i < 4; i++) {
                assert(fabs(r.c.slope[i] * sign - .3846153846153846) < 1e-10);
                assert(fabs(r.c.duty[i] * g.motor_sign[i] * sign - want) <
                       1e-10);
            }
        }
    }
    puts("PASS local PID unsaturated D, both signs, all four outputs");
}

/** \brief           Exercise command age, output gates and feedback limits. */
int main(void) {
    local_manual();
    manual_power();
    manual_deadline();
    manual_neutral();
    manual_stall();
    pid_test();
    damping();
    feedforward_test();
    stall_budget();
    shutdown_history();
    quiet_feedback();
    wrap();
    windows();
    duty_ceiling();
    permission();
    failures();
    monotonic();
    endurance();
    sensors();
    return 0;
}
