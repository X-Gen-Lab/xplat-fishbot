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

/** \brief           Deduct all elapsed time before deriving a local deadline.
 */
static bool deadline(fb_request_t* r, uint64_t issued, uint64_t epoch_now,
                     uint64_t budget, uint32_t uncertainty_us,
                     uint64_t received) {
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
    r->deadline = received + (budget - age);
    return true;
}

bool fb_command_window(fb_request_t* r, uint64_t issued, uint64_t epoch_now,
                       uint32_t ttl_ms, uint32_t uncertainty_us,
                       uint64_t received) {
    uint64_t budget = (uint64_t)ttl_ms * 1000;
    if (budget > FB_MAX_TTL_US)
        budget = FB_MAX_TTL_US;
    return deadline(r, issued, epoch_now, budget, uncertainty_us, received);
}

bool fb_manual_drive_window(fb_request_t* r, uint64_t issued,
                            uint64_t received) {
    return deadline(r, issued, received, FB_MANUAL_DRIVE_US, 0, received);
}

/** \brief           Unversioned producers never inherit a wider manual cap. */
static double fallback(const fb_calibration_t* g) {
    return g->default_duty ? g->default_duty : g->max_duty;
}

/** \brief           Validate geometry, polarity and closed-loop limits. */
static bool configured(const fb_calibration_t* g) {
    fb_pid_t p = g->manual_pid;
    if ((p.kp100 || p.ki100 || p.kd1000) &&
        !(g->local_manual && fb_pid_valid(p)))
        return false;
    double speeds[4];
    double peak = g->g.max_mps;
    if (g->ff_knee_mps &&
        !(g->ff_blend_mps > 0 && g->ff_knee_mps >= g->ff_blend_mps &&
          g->ff_knee_mps < peak))
        return false;
    if ((g->ff_offset || g->ff_blend_mps || g->ff_quadratic) &&
        !(g->local_manual && g->ff_offset >= 0 && g->ff_quadratic >= 0 &&
          g->ff_blend_mps > 0 && g->ff_blend_mps <= peak &&
          g->ff_offset + g->ff_quadratic * peak * peak <= g->max_duty))
        return false;
    if (g->imu_axis < -3 || g->imu_axis > 3 ||
        !(fabs(g->gyro_bias_radps) <= 1) ||
        !fb_motion_targets(&g->g, (fb_planar_t){0}, 0, 0, 1, speeds) ||
        !(g->kp > 0 && g->kp < 100 && g->ki >= 0 && g->ki < 1000 &&
          g->max_duty > 0 && g->max_duty <= 1 && g->deadband >= 0 &&
          g->deadband < fallback(g) && fallback(g) <= g->max_duty &&
          ((g->min_gain_mps == 0 && g->min_tau_s == 0 && g->max_tau_s == 0) ||
           (g->min_gain_mps > 0 && isfinite(g->min_gain_mps) &&
            g->min_tau_s > 0 && g->min_tau_s <= g->max_tau_s &&
            isfinite(g->max_tau_s))) &&
          g->max_feedback_mps > g->g.max_mps && g->max_feedback_mps < 100) ||
        (g->channel_mask != 1 && g->channel_mask != 15) ||
        (g->local_manual && (g->commissioned || g->channel_mask != 15 ||
                             g->g.type != FB_MECANUM_X || !g->manual_min_mv)))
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
    c->duty_limit = fallback(cfg);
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
        if (fault) {
            c->fault_write_mask = c->write_mask;
            ++c->faults;
        }
    }
    c->arm_epoch = c->idle_token = c->deadline = 0;
    c->pid = (fb_pid_t){0};
    c->duty_limit = fallback(&c->cfg);
    c->cmd = (fb_planar_t){0};
    memset(c->target, 0, sizeof c->target);
    if (c->planner.width && c->planner.width <= FB_SMOOTH_MAX)
        fb_plan_init(&c->planner, &c->cfg.limits);
}

/** \brief           Issue a fresh token only to an eligible producer. */
static void idle(fb_controller_t* c, uint64_t now, bool eligible) {
    c->state = FB_IDLE;
    c->idle_since = now;
    c->idle_token = c->session && eligible ? ++c->generation : 0;
}

/** \brief           Require proof issued entirely inside this epoch. */
static bool fresh(const fb_request_t* r, const fb_controller_t* c,
                  uint64_t token, uint64_t now) {
    uint64_t since = c->state == FB_IDLE ? c->idle_since : c->armed_since;
    /* IDLE admits only ARM. A manual DRIVE must also fit its ticket age. */
    bool drive = c->cfg.local_manual && c->state != FB_IDLE;
    uint64_t limit = drive ? FB_MANUAL_DRIVE_US : FB_MAX_TTL_US;
    uint64_t age = drive ? r->source_age_us : 0;
    return r->received >= since && r->received - since >= r->source_age_us &&
           token && r->session == c->session && r->token == token && r->seq &&
           r->received <= now && now < r->deadline && age < limit &&
           r->deadline - r->received <= limit - age;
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
        /* No part of the sample spanning the zero write is evidence.
         * A changed count moves the baseline to the end of this sample. */
        if (c->duty[i])
            c->quiet_from[i] = 0;
        else if (n || !c->quiet_from[i])
            c->quiet_from[i] = s->end;
        uint64_t quiet_time = c->quiet_from[i] ? s->end - c->quiet_from[i] : 0;
        c->quiet_us[i] =
            quiet_time > UINT32_MAX ? UINT32_MAX : (uint32_t)quiet_time;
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

static void timing_fault(fb_controller_t* c, uint64_t now);

/** \brief           Consume one mailbox snapshot without accessing drivers. */
static void supervise(fb_controller_t* c, const fb_mailbox_t* m, uint64_t now,
                      bool powered) {
    bool eligible =
        c->cfg.commissioned || (c->cfg.local_manual && m->mobile && powered);
    bool changed = m->session != c->session;
    if (changed) {
        c->session = m->session;
        c->request_id = 0;
        c->last_seq = 0;
    }
    if (c->state == FB_BOOT) {
        idle(c, now, eligible);
        return;
    }
    if (c->state == FB_STOP) {
        if (stopped(c, now)) {
            if (!m->revoke)
                idle(c, now, eligible);
        } else if (now - c->stop_since >= 1000000) {
            halt(c, FB_STOP_TIMEOUT, now, true);
        }
        return;
    }
    if (m->revoke || changed ||
        ((!m->session || !eligible) && c->state != FB_IDLE)) {
        halt(c, m->revoke ? FB_REVOKED : FB_DISCONNECTED, now, false);
        return;
    }
    if (c->state == FB_IDLE) {
        if (now - c->idle_since >= 2000000)
            idle(c, now, eligible);
        const fb_request_t* r = &m->enable;
        if (m->has_enable && stopped(c, now) && eligible &&
            fresh(r, c, c->idle_token, now) && r->received >= c->idle_since &&
            r->seq > c->request_id && !r->velocity.x && !r->velocity.y &&
            !r->velocity.yaw) {
            double limit =
                m->arm_duty_pct ? m->arm_duty_pct / 100.0 : fallback(&c->cfg);
            fb_pid_t pid = m->arm_pid;
            bool custom = pid.kp100 || pid.ki100 || pid.kd1000;
            if ((custom && (!m->mobile || !c->cfg.local_manual ||
                            !c->cfg.manual_pid.kp100 || !fb_pid_valid(pid))) ||
                limit > c->cfg.max_duty || limit <= c->cfg.deadband) {
                halt(c, FB_BAD_COMMAND, now, false);
                return;
            }
            if (UINT64_MAX - now < FB_MAX_TTL_US) {
                timing_fault(c, now);
                return;
            }
            c->pid = custom ? pid : c->cfg.manual_pid;
            c->duty_limit = limit;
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

/** \brief           Continuous through zero and symmetric about rest. */
static double feedforward(const fb_calibration_t* g, double speed) {
    if (!g->ff_blend_mps || !speed)
        return 0;
    double blend = fmin(1., fabs(speed) / g->ff_blend_mps);
    double u = g->ff_offset * blend + g->ff_quadratic * speed * speed;
    if (g->ff_knee_mps && fabs(speed) > g->ff_knee_mps) {
        /* Preserve the original curve and slope through the old limit.
         * The measured common full-speed point uses the remaining range. */
        double top = g->g.max_mps;
        double x = (fabs(speed) - g->ff_knee_mps) / (top - g->ff_knee_mps);
        double headroom =
            g->max_duty - (g->ff_offset + g->ff_quadratic * top * top);
        u += headroom * x * x;
    }
    return copysign(u, speed);
}

bool fb_control_retune(fb_controller_t* c, double kp, double ki) {
    if (c->cfg.manual_pid.kp100 || c->state == FB_FAULT ||
        !(kp > 0 && kp < 100 && ki >= 0 && ki < 1000))
        return false;
    if (c->cfg.kp == kp && c->cfg.ki == ki)
        return true;
    double next[4] = {0};
    for (int i = 0; i < 4; ++i) {
        if (c->state == FB_RUN && (c->cfg.channel_mask & (1u << i)) &&
            c->target[i] != 0 && !c->reversing_us[i]) {
            next[i] = c->duty[i] * c->cfg.motor_sign[i] -
                      feedforward(&c->cfg, c->target[i]) -
                      kp * (c->target[i] - c->measured[i]);
            if (!(fabs(next[i]) <= c->duty_limit))
                return false;
        }
    }
    memcpy(c->integral, next, sizeof next);
    c->cfg.kp = kp;
    c->cfg.ki = ki;
    return true;
}

/** \brief           Distinguish the port quantum from motor deadband. */
static bool effective(const fb_controller_t* c, double duty) {
    return fabs(duty) * FB_DUTY_TICKS >= 1 && fabs(duty) > c->cfg.deadband;
}

/** \brief           Use the same truncation as the PWM compare register. */
static bool above_half(double duty) {
    return (unsigned)(fabs(duty) * FB_DUTY_TICKS) > FB_DUTY_TICKS / 2;
}

/** \brief           Integrate the old command through a sample or write. */
static void accrue(fb_controller_t* c, int i, uint64_t now) {
    bool driven = effective(c, c->duty[i]);
    uint64_t span = now - c->applied_at[i];
    if (c->cfg.local_manual && above_half(c->duty[i]))
        c->high_us[i] = span > UINT32_MAX - c->high_us[i]
                            ? UINT32_MAX
                            : c->high_us[i] + (uint32_t)span;
    else
        c->high_us[i] = 0;
    double dt = span * 1e-6;
    double speed = fabs(c->target[i]);
    if (c->cfg.min_gain_mps > 0) {
        /* No access to actual shaft speed, load or an injected stall.
         * Under the calibrated load and inertia envelope, use
         * x/(1+x) <= 1-exp(-x) <= x (rise and decay respectively). */
        double goal =
            driven ? c->cfg.min_gain_mps * (fabs(c->duty[i]) - c->cfg.deadband)
                   : 0;
        double start = c->supported_mps[i];
        double ratio = goal >= start ? dt / (c->cfg.max_tau_s + dt)
                                     : fmin(1., dt / c->cfg.min_tau_s);
        double end = start + (goal - start) * ratio;
        c->supported_mps[i] = end;
        /* For long decays the linear bound reaches zero early. */
        double average =
            goal < start && dt > c->cfg.min_tau_s ? goal : (start + end) * .5;
        speed = fmin(speed, fmax(0., average));
    }
    if (driven) {
        c->stall_distance[i] += speed * dt;
        c->stall_us[i] = span > UINT32_MAX - c->stall_us[i]
                             ? UINT32_MAX
                             : c->stall_us[i] + (uint32_t)span;
    }
    c->applied_at[i] = now;
}

/** \brief           Consume each encoder observation only at sample time. */
static void progress(fb_controller_t* c, int i, uint64_t now) {
    accrue(c, i, now);
    if (c->quiet_us[i] >= 50000 || c->direction[i] * c->measured[i] > 0) {
        c->high_us[i] = 0;
        c->stall_us[i] = 0;
        c->stall_distance[i] = 0;
        if (c->quiet_us[i] >= 50000 && c->supported_mps[i] > 0)
            c->supported_mps[i] = 0;
    }
}

/** \brief           Stage PI state until every channel commits. */
static bool compute(fb_controller_t* c, uint32_t dt, uint64_t now,
                    double target[4], double integral[4], double duty[4]) {
    const fb_calibration_t* g = &c->cfg;
    for (int i = 0; i < 4; ++i)
        progress(c, i, now);
    if (!fb_plan_step(&c->planner, &g->g, &g->limits, c->cmd, target)) {
        halt(c, FB_BAD_COMMAND, now, false);
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        /* Account for the preceding physical output, even if the newly
         * planned target would now be zero. Feedback at this sample wins. */
        if (g->local_manual && c->high_us[i] >= FB_MANUAL_STALL_US) {
            c->failed_wheel = (unsigned)i + 1;
            c->stall.driven_us = c->high_us[i];
            c->stall.duty = c->duty[i];
            c->stall.target_mps = c->target[i];
            halt(c, FB_STALLED, now, true);
            return false;
        }
        if (!(g->channel_mask & (1u << i)) || target[i] == 0) {
            c->filtered[i] = c->slope[i] = 0;
            c->reversing_us[i] = 0;
            continue;
        }
        int sign = target[i] > 0 ? 1 : -1;
        if (c->direction[i] && sign != c->direction[i] &&
            c->quiet_us[i] < 50000) {
            c->filtered[i] = c->slope[i] = 0;
            c->reversing_us[i] += dt;
            if (c->reversing_us[i] >= 1000000) {
                c->failed_wheel = (unsigned)i + 1;
                halt(c, FB_STOP_TIMEOUT, now, true);
                return false;
            }
            continue;
        }
        c->reversing_us[i] = 0;
        double e = target[i] - c->measured[i];
        double kp = g->kp, ki = g->ki, d = 0, seconds = dt * 1e-6;
        if (c->pid.kp100) {
            /* Filter only feedback used for torque. Progress, reversal,
             * telemetry and odometry always see raw encoder deltas. */
            double dv =
                (c->measured[i] - c->filtered[i]) * seconds / (.016 + seconds);
            c->filtered[i] += dv;
            c->slope[i] += (dv - seconds * c->slope[i]) / (.030 + seconds);
            e = target[i] - c->filtered[i];
            kp = c->pid.kp100 * .01;
            ki = c->pid.ki100 * .01;
            d = c->pid.kd1000 * .001 * c->slope[i];
            /* Reduce accumulation during acceleration, retain breakaway
             * authority at rest and full correction on overspeed. */
            if (e * c->filtered[i] > 0 && fabs(e) > .015)
                ki *= .15;
        }
        /* Derivative on measurement avoids a command kick. Include the
         * complete command in both saturation and anti-windup. */
        double p = feedforward(g, target[i]) + kp * e - d;
        double next = c->integral[i] + ki * e * seconds;
        if (!isfinite(p + next)) {
            halt(c, FB_BAD_MATH, now, true);
            return false;
        }
        double limit = c->duty_limit;
        if ((p + next > limit && e > 0) || (p + next < -limit && e < 0))
            next = c->integral[i];
        integral[i] = fmax(-limit, fmin(limit, next));
        duty[i] = g->motor_sign[i] * fmax(-limit, fmin(limit, p + integral[i]));
        /* A speed overshoot can reduce torque to zero, never reverse the
         * bridge. */
        if (duty[i] * g->motor_sign[i] * sign < 0) {
            duty[i] = 0;
            /* Below one count per sample, a single edge is not a
             * sustained overspeed. Retain only same-direction bias. */
            if (fabs(target[i]) * (dt * 1e-6) >= g->g.meters_per_count[i] ||
                integral[i] * sign < 0)
                integral[i] = 0;
        }
        /* The next shutdown can complete as late as the next release
         * plus one transaction. Work with differences, even near wrap. */
        uint64_t reserve = 2 * FB_PERIOD_US - (now - c->prev_release);
        if (!g->local_manual && effective(c, duty[i]) &&
            c->stall_us[i] >= 300000 - reserve &&
            c->stall_distance[i] >= g->g.meters_per_count[i]) {
            c->failed_wheel = (unsigned)i + 1;
            c->stall.driven_us = c->stall_us[i];
            c->stall.duty = c->duty[i];
            c->stall.target_mps = c->target[i];
            halt(c, FB_STALLED, now, true);
            return false;
        }
    }
    return true;
}

/** \brief           Preserve the transaction's first timing violation. */
static void timing_fault(fb_controller_t* c, uint64_t now) {
    if (!c->timing_failed && c->timing_faults != UINT32_MAX)
        ++c->timing_faults;
    c->timing_failed = true;
    c->odom_valid = false;
    halt(c, FB_TIMING, now, true);
}

/** \brief           Track monotonic time independently of lease policy. */
static void observe_time(fb_controller_t* c, const fb_feedback_t* s,
                         uint64_t now) {
    bool rewind = now < c->checked_us || now < s->release;
    uint64_t elapsed = now < s->release ? 0 : now - s->release;
    if (elapsed > c->worst_us)
        c->worst_us = elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed;
    if (now > c->checked_us)
        c->checked_us = now;
    c->overrun |= elapsed >= FB_PERIOD_US;
    if (rewind || c->overrun)
        timing_fault(c, now);
}

bool fb_control_checkpoint(fb_controller_t* c, const fb_feedback_t* s,
                           uint64_t now) {
    observe_time(c, s, now);
    if ((c->state == FB_RUN || c->state == FB_ARMED) && now >= c->deadline) {
        c->odom_valid = false;
        halt(c, FB_EXPIRED, now, false);
        return false;
    }
    return !c->timing_failed;
}

/** \brief           Recheck cancellation and timing around each write. */
static bool guard(fb_controller_t* c, const fb_feedback_t* s,
                  const fb_actuator_t* a) {
    bool cancel = a->cancelled(a->ctx);
    if (!fb_control_checkpoint(c, s, a->clock_us(a->ctx)))
        return false;
    if (cancel)
        halt(c, FB_REVOKED, c->checked_us, false);
    return c->state == FB_RUN;
}

void fb_control_step(fb_controller_t* c, const fb_feedback_t* s,
                     const fb_mailbox_t* m, const fb_actuator_t* a) {
    double target[4], integral[4] = {0}, duty[4] = {0};
    bool already_late;
    uint64_t now = s->end;
    uint64_t dt = now >= c->previous ? now - c->previous : 0;
    ++c->cycle;
    c->write_mask = 0;
    c->off_failed = c->timing_failed = c->overrun = false;
    c->odom_valid = false;
    if (m->emergency)
        halt(c, FB_ESTOP, now, true);
    observe_time(c, s, s->start);
    if (s->missed || now < s->start || now - s->start > 1000 ||
        (c->baseline && c->state != FB_FAULT &&
         (dt < 5000 || dt > 15000 || s->release <= c->prev_release ||
          s->release - c->prev_release != FB_PERIOD_US)))
        timing_fault(c, now);
    observe_time(c, s, now);
    if (c->state == FB_FAULT)
        goto off;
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
    bool powered = s->supply_ready && s->supply_mv >= c->cfg.manual_min_mv;
    supervise(c, m, now, powered);
    if (c->state != FB_RUN)
        goto off;
    /* A manual zero is the joystick deadman. Drop the ramp immediately,
     * still checking feedback and the preceding high-duty interval. */
    bool neutral = c->cfg.local_manual && !c->cmd.x && !c->cmd.y && !c->cmd.yaw;
    if (neutral && !fb_plan_init(&c->planner, &c->cfg.limits)) {
        halt(c, FB_BAD_CONFIG, now, true);
        goto off;
    }
    if (!compute(c, (uint32_t)dt, now, target, integral, duty)) {
        if (c->reason == FB_STALLED)
            c->stall.supply_mv = s->supply_mv;
        goto off;
    }
    if (neutral) {
        memset(c->target, 0, sizeof c->target);
        goto off;
    }
    if (!guard(c, s, a))
        goto off;
    for (unsigned i = 0; i < 4; ++i) {
        if (!a->write(a->ctx, i, duty[i])) {
            c->failed_wheel = i + 1;
            halt(c, FB_WRITE_FAILED, now, true);
            fb_control_checkpoint(c, s, a->clock_us(a->ctx));
            goto off;
        }
        c->write_mask |= 1u << i;
        if (!guard(c, s, a))
            goto off;
        /* The previous target and duty own the entire hold, including
         * the interval between feedback and this write acknowledgement. */
        accrue(c, i, c->checked_us);
        if (!above_half(duty[i]) || duty[i] * c->duty[i] <= 0)
            c->high_us[i] = 0;
        if (duty[i]) {
            int sign = target[i] > 0 ? 1 : -1;
            if (c->cfg.min_gain_mps > 0 && c->direction[i] &&
                sign != c->direction[i]) {
                /* During unpowered decay the speed magnitude decreases.
                 * Less than one count over the quiet interval bounds the
                 * remaining opposing speed by distance / time. */
                c->supported_mps[i] =
                    -c->cfg.g.meters_per_count[i] * 1e6 / c->quiet_us[i];
            }
            c->direction[i] = sign;
        }
    }
    memcpy(c->target, target, sizeof target);
    memcpy(c->duty, duty, sizeof duty);
    memcpy(c->integral, integral, sizeof integral);
    c->disabled = false;
    if (fb_control_checkpoint(c, s, a->clock_us(a->ctx)))
        return;
off:
    already_late = c->timing_failed;
    fb_control_off(c, a);
    if (!fb_control_checkpoint(c, s, a->clock_us(a->ctx)) && !already_late) {
        fb_control_off(c, a);
        fb_control_checkpoint(c, s, a->clock_us(a->ctx));
    }
}

void fb_control_off(fb_controller_t* c, const fb_actuator_t* a) {
    memset(c->filtered, 0, sizeof c->filtered);
    memset(c->slope, 0, sizeof c->slope);
    memset(c->integral, 0, sizeof c->integral);
    memset(c->duty, 0, sizeof c->duty);
    memset(c->stall_us, 0, sizeof c->stall_us);
    memset(c->high_us, 0, sizeof c->high_us);
    memset(c->reversing_us, 0, sizeof c->reversing_us);
    c->disabled = a->off(a->ctx);
    memset(c->stall_distance, 0, sizeof c->stall_distance);
    memset(c->supported_mps, 0, sizeof c->supported_mps);
    if (!c->disabled) {
        c->off_failed = true;
        if (c->off_failures != UINT32_MAX)
            ++c->off_failures;
        halt(c, FB_OFF_FAILED, c->checked_us, true);
    }
}
