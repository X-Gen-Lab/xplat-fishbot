/**
 * \file            control.c
 * \brief           Single-worker command, feedback and output contract.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "fishbot/control.h"
#include <math.h>
#include <string.h>

bool fb_command_window(fb_request_t* r, uint64_t issued, uint64_t epoch_now,
                       uint32_t ttl_ms, uint32_t uncertainty_us,
                       uint64_t received) {
    uint64_t budget = ttl_ms < 250 ? ttl_ms * 1000u : FB_MAX_TTL_US;
    r->received = received;
    r->deadline = 0;
    r->source_age_us = 0;
    if (!issued || epoch_now < issued || budget <= uncertainty_us)
        return false;
    budget -= uncertainty_us;
    uint64_t age = epoch_now - issued;
    if (age >= budget || UINT64_MAX - received < budget - age)
        return false;
    r->source_age_us = (uint32_t)age + uncertainty_us;
    r->deadline = received + budget - age;
    return true;
}

/** \brief           Validate geometry, polarity and closed-loop limits. */
static bool configured(const fb_calibration_t* g) {
    double speeds[4];
    if (g->imu_axis < -3 || g->imu_axis > 3 ||
        !(fabs(g->gyro_bias_radps) <= 1) ||
        !fb_motion_targets(&g->g, (fb_planar_t){0}, 0, 0, 1, speeds) ||
        !(g->kp > 0 && g->kp < 100 && g->ki >= 0 && g->ki < 1000 &&
          g->max_duty > 0 && g->max_duty <= 1 &&
          g->max_feedback_mps > g->g.max_mps && g->max_feedback_mps < 100) ||
        (g->channel_mask != 1 && g->channel_mask != 15))
        return false;
    for (int i = 0; i < 4; ++i) {
        if ((g->motor_sign[i] != 1 && g->motor_sign[i] != -1) ||
            (g->encoder_sign[i] != 1 && g->encoder_sign[i] != -1) ||
            !(g->g.meters_per_count[i] > 0 && g->g.meters_per_count[i] < 1))
            return false;
    }
    return true;
}

void fb_control_init(fb_controller_t* c, const fb_calibration_t* cfg) {
    memset(c, 0, sizeof *c);
    c->cfg = *cfg;
    if (!configured(cfg) || !fb_plan_init(&c->planner, &cfg->limits)) {
        c->reason = FB_BAD_CONFIG;
        c->state = FB_FAULT;
        c->faults = 1;
    }
}

/** \brief           Preserve the first latched cause and clear permission. */
static void halt(fb_controller_t* c, fb_drive_reason_t reason, uint64_t now,
                 bool fault) {
    if (c->state == FB_FAULT)
        return;
    if (fault || c->state != FB_STOP) {
        c->state = fault ? FB_FAULT : FB_STOP;
        c->reason = reason;
        c->stop_since = now;
        c->quiet_since = 0;
        if (fault)
            ++c->faults;
    }
    c->arm_epoch = c->idle_token = c->deadline = 0;
    c->cmd = (fb_planar_t){0};
    memset(c->target, 0, sizeof c->target);
    if (c->planner.width && c->planner.width <= FB_SMOOTH_MAX)
        fb_plan_init(&c->planner, &c->cfg.limits);
}

/** \brief           Issue a fresh token only for a commissioned session. */
static void idle(fb_controller_t* c, uint64_t now) {
    c->state = FB_IDLE;
    c->idle_since = now;
    c->idle_token = c->session && c->cfg.commissioned ? ++c->generation : 0;
}

/** \brief           Require proof issued entirely inside this epoch. */
static bool fresh(const fb_request_t* r, const fb_controller_t* c,
                  uint64_t token, uint64_t now) {
    uint64_t since = c->state == FB_IDLE ? c->idle_since : c->armed_since;
    return r->received >= since && r->received - since >= r->source_age_us &&
           token && r->session == c->session && r->token == token && r->seq &&
           r->received <= now && now < r->deadline &&
           r->deadline - r->received <= FB_MAX_TTL_US;
}

/** \brief           Identify one unambiguous channel, or retain unknown. */
static unsigned channel(unsigned mask) {
    for (unsigned i = 0; i < 4; ++i)
        if (mask == (1u << i))
            return i + 1;
    return 0;
}

/** \brief           Unwrap modulo counters before converting to SI units. */
static bool observe(fb_controller_t* c, const fb_feedback_t* s, uint32_t dt) {
    int32_t delta[4];
    unsigned invalid = 0;
    bool quiet = true;
    for (int i = 0; i < 4; ++i) {
        uint32_t diff = s->count[i] - c->counts[i];
        int64_t n =
            diff <= INT32_MAX ? (int64_t)diff : (int64_t)diff - 4294967296LL;
        double distance = (double)n * c->cfg.g.meters_per_count[i];
        if (n == INT32_MIN ||
            fabs(distance) > c->cfg.max_feedback_mps * dt * 1e-6) {
            invalid |= 1u << i;
            continue;
        }
        delta[i] = (int32_t)n * c->cfg.encoder_sign[i];
        if (n != 0)
            quiet = false;
        if (n || c->duty[i])
            c->quiet_us[i] = 0;
        else if (c->quiet_us[i] < 1000000)
            c->quiet_us[i] += dt;
    }
    if (invalid) {
        c->failed_wheel = channel(invalid);
        return false;
    }
    if (!fb_estimate_step(c, s, delta, dt))
        return false;
    if (!quiet)
        c->quiet_since = 0;
    else if (!c->quiet_since)
        c->quiet_since = s->end;
    return true;
}

/** \brief           Require disabled output and a quiet encoder interval. */
static bool stopped(const fb_controller_t* c, uint64_t now) {
    return c->disabled && c->quiet_since && now - c->quiet_since >= 100000;
}

/** \brief           Consume one mailbox snapshot without accessing drivers. */
static void supervise(fb_controller_t* c, const fb_mailbox_t* m, uint64_t now) {
    bool changed = m->session != c->session;
    if (changed) {
        c->session = m->session;
        c->request_id = 0;
        c->last_seq = 0;
    }
    if (c->state == FB_BOOT) {
        idle(c, now);
        return;
    }
    if (c->state == FB_STOP) {
        if (stopped(c, now)) {
            if (!m->revoke)
                idle(c, now);
        } else if (now - c->stop_since >= 1000000) {
            halt(c, FB_STOP_TIMEOUT, now, true);
        }
        return;
    }
    if (m->revoke || changed || (!m->session && c->state != FB_IDLE)) {
        halt(c, m->revoke ? FB_REVOKED : FB_DISCONNECTED, now, false);
        return;
    }
    if (c->state == FB_IDLE) {
        if (now - c->idle_since >= 2000000)
            idle(c, now);
        const fb_request_t* r = &m->enable;
        if (m->has_enable && stopped(c, now) && c->cfg.commissioned &&
            fresh(r, c, c->idle_token, now) && r->received >= c->idle_since &&
            r->seq > c->request_id && !r->velocity.x && !r->velocity.y &&
            !r->velocity.yaw) {
            c->request_id = r->seq;
            c->idle_token = 0;
            c->arm_epoch = ++c->generation;
            c->deadline = now + FB_MAX_TTL_US;
            c->state = FB_ARMED;
            c->last_receipt = c->armed_since = now;
            c->reason = FB_OKAY;
            c->last_seq = 0;
        }
        return; /* an enable never moves a wheel in the same cycle */
    }
    if (now >= c->deadline) {
        halt(c, FB_EXPIRED, now, false);
        return;
    }
    if (m->has_drive) {
        const fb_request_t* r = &m->drive;
        if (!fresh(r, c, c->arm_epoch, now) || r->received < c->last_receipt ||
            r->seq <= c->last_seq) {
            halt(c, FB_BAD_COMMAND, now, false);
            return;
        }
        c->last_receipt = r->received;
        c->last_seq = r->seq;
        c->cmd = r->velocity;
        c->deadline = r->deadline;
        c->state = FB_RUN;
    }
}

bool fb_control_retune(fb_controller_t* c, double kp, double ki) {
    if (c->state == FB_FAULT || !(kp > 0 && kp < 100 && ki >= 0 && ki < 1000))
        return false;
    if (c->cfg.kp == kp && c->cfg.ki == ki)
        return true;
    double next[4] = {0};
    for (int i = 0; i < 4; ++i) {
        if (c->state == FB_RUN && (c->cfg.channel_mask & (1u << i)) &&
            c->target[i] != 0 && !c->reversing_us[i]) {
            next[i] = c->duty[i] * c->cfg.motor_sign[i] -
                      kp * (c->target[i] - c->measured[i]);
            if (!(fabs(next[i]) <= c->cfg.max_duty))
                return false;
        }
    }
    memcpy(c->integral, next, sizeof next);
    c->cfg.kp = kp;
    c->cfg.ki = ki;
    return true;
}

/** \brief           Stage PI state until every channel commits. */
static bool compute(fb_controller_t* c, uint32_t dt, uint64_t now,
                    double integral[4], double duty[4]) {
    const fb_calibration_t* g = &c->cfg;
    double* target = c->target;
    if (!fb_plan_step(&c->planner, &g->g, &g->limits, c->cmd, target)) {
        halt(c, FB_BAD_COMMAND, now, false);
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        /* A short coast or an uncommitted reversal cannot clear a stall. */
        if (c->quiet_us[i] >= 50000 || c->direction[i] * c->measured[i] > 0)
            c->stall_us[i] = 0;
        if (!(g->channel_mask & (1u << i)) || target[i] == 0) {
            c->reversing_us[i] = 0;
            continue;
        }
        int sign = target[i] > 0 ? 1 : -1;
        if (c->direction[i] && sign != c->direction[i] &&
            c->quiet_us[i] < 50000) {
            c->reversing_us[i] += dt;
            if (c->reversing_us[i] >= 1000000) {
                c->failed_wheel = (unsigned)i + 1;
                halt(c, FB_STOP_TIMEOUT, now, true);
                return false;
            }
            continue;
        }
        c->reversing_us[i] = 0;
        c->direction[i] = sign;
        double e = target[i] - c->measured[i];
        double p = g->kp * e;
        double next = c->integral[i] + g->ki * e * (dt * 1e-6);
        if (!isfinite(p + next)) {
            halt(c, FB_BAD_MATH, now, true);
            return false;
        }
        double limit = g->max_duty;
        if ((p + next > limit && e > 0) || (p + next < -limit && e < 0))
            next = c->integral[i];
        integral[i] = fmax(-limit, fmin(limit, next));
        duty[i] = g->motor_sign[i] * fmax(-limit, fmin(limit, p + integral[i]));
        /* A speed overshoot can reduce torque to zero, never reverse the
         * bridge. */
        if (duty[i] * g->motor_sign[i] * sign < 0)
            duty[i] = integral[i] = 0;
        if (target[i] * c->measured[i] <= 0)
            c->stall_us[i] += dt;
        else
            c->stall_us[i] = 0;
        if (c->stall_us[i] >= 300000) {
            c->failed_wheel = (unsigned)i + 1;
            halt(c, FB_STALLED, now, true);
            return false;
        }
    }
    return true;
}

/** \brief           Recheck cancellation and timing around each write. */
static bool guard(fb_controller_t* c, const fb_feedback_t* s,
                  const fb_actuator_t* a, uint64_t* last) {
    bool cancel = a->cancelled(a->ctx);
    uint64_t now = a->clock_us(a->ctx);
    bool rewind = now < *last;
    *last = now;
    if (rewind || now - s->release >= FB_PERIOD_US)
        halt(c, FB_TIMING, now, true);
    else if (cancel || now >= c->deadline)
        halt(c, cancel ? FB_REVOKED : FB_EXPIRED, now, false);
    return c->state == FB_RUN;
}

void fb_control_step(fb_controller_t* c, const fb_feedback_t* s,
                     const fb_mailbox_t* m, const fb_actuator_t* a) {
    double integral[4] = {0}, duty[4] = {0};
    uint64_t now = s->end, last = now;
    uint64_t dt = now - c->previous;
    ++c->cycle;
    c->write_mask = 0;
    c->odom_valid = false;
    if (m->emergency)
        halt(c, FB_ESTOP, now, true);
    if (c->state == FB_FAULT)
        goto off;
    if ((c->baseline && s->release <= c->prev_release) || s->missed ||
        s->start < s->release || now < s->start || now - s->start > 1000 ||
        now - s->release >= FB_PERIOD_US ||
        (c->baseline && (dt < 5000 || dt > 15000 ||
                         s->release - c->prev_release != FB_PERIOD_US))) {
        halt(c, FB_TIMING, now, true);
        goto off;
    }
    if (s->valid != 15 || (c->baseline && !observe(c, s, (uint32_t)dt))) {
        if (s->valid != 15)
            c->failed_wheel = channel(15u ^ s->valid);
        halt(c, FB_BAD_SAMPLE, now, true);
        goto off;
    }
    c->odom_valid = c->baseline;
    c->baseline = true;
    memcpy(c->counts, s->count, sizeof c->counts);
    c->previous = now;
    c->prev_release = s->release;
    supervise(c, m, now);
    if (c->state != FB_RUN || !compute(c, (uint32_t)dt, now, integral, duty))
        goto off;
    for (unsigned i = 0; i < 4; ++i) {
        if (!guard(c, s, a, &last))
            goto off;
        if (!a->write(a->ctx, i, duty[i])) {
            c->failed_wheel = i + 1;
            halt(c, FB_WRITE_FAILED, now, true);
            goto off;
        }
        c->write_mask |= 1u << i;
    }
    if (!guard(c, s, a, &last))
        goto off;
    memcpy(c->duty, duty, sizeof duty);
    memcpy(c->integral, integral, sizeof integral);
    c->disabled = false;
    goto finish;
off:
    c->checked_us = last;
    fb_control_off(c, a);
finish:
    c->checked_us = last;
    if (!fb_control_checkpoint(c, s, a->clock_us(a->ctx)))
        fb_control_off(c, a);
}

void fb_control_off(fb_controller_t* c, const fb_actuator_t* a) {
    memset(c->integral, 0, sizeof c->integral);
    memset(c->duty, 0, sizeof c->duty);
    memset(c->stall_us, 0, sizeof c->stall_us);
    memset(c->reversing_us, 0, sizeof c->reversing_us);
    c->disabled = a->off(a->ctx);
    if (!c->disabled)
        halt(c, FB_OFF_FAILED, c->checked_us, true);
}

bool fb_control_checkpoint(fb_controller_t* c, const fb_feedback_t* s,
                           uint64_t now) {
    bool late = now < c->checked_us || now < s->release ||
                now - s->release >= FB_PERIOD_US;
    bool expired =
        (c->state == FB_RUN || c->state == FB_ARMED) && now >= c->deadline;
    c->checked_us = now;
    if (now - s->release > c->worst_us && now - s->release <= UINT32_MAX)
        c->worst_us = (uint32_t)(now - s->release);
    if (late || expired) {
        c->odom_valid = false;
        halt(c, late ? FB_TIMING : FB_EXPIRED, now, late);
        return false;
    }
    return true;
}
