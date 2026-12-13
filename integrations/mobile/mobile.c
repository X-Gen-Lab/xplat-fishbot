/**
 * \file            mobile.c
 * \brief           Single-writer leases, admission and snapshot projection.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */
#include "mobile.h"
#include "codec.h"
#include "profile.h"
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

enum { TICKETS = 8, TTL_MS = 150 };
typedef struct {
    uint64_t number, issued;
} ticket_t;
typedef struct {
    ticket_t history[TICKETS];
    uint64_t session, published;
    uint32_t id, faults, change;
    unsigned next, failures;
    bool trusted;
} client_t;
typedef struct {
    client_t* client;
    uint64_t number, session, expires, request, epoch, last_issue;
    uint64_t idle_until, idle_span;
    uint32_t seq, edge_seq;
    bool navigation, moving;
} lease_t;

static const fb_mobile_options_t* s_options;
static client_t s_clients[FB_CLIENTS];
static lease_t s_lease;
static uint64_t s_now, s_withdrawn;
static uint64_t s_last_session, s_last_token, s_old_session, s_old_token;
static uint32_t s_version;
static bool s_pending, s_withdrawing;
static const char* const s_states[] = {"BOOT", "IDLE", "ARMED",
                                       "RUN",  "STOP", "FAULT"};

/** \brief           Select exactly one local or DDS value boundary. */
static bool submit(const fb_mailbox_t* m) {
    if (s_options->radio_submit && !m->revoke)
        return s_options->radio_submit(m);
    return s_options->submit ? s_options->submit(m) : fb_mobile_submit(m);
}

/** \brief           Withdraw before permitting another transaction. */
static bool withdraw(void) {
    bool cancel = !s_lease.navigation || s_options->navigate(true, 0, 0, 0, 0);
    bool ok =
        submit(&(fb_mailbox_t){.session = s_lease.session, .revoke = true});
    s_lease = (lease_t){0};
    /* A close callback has no timestamp. Bound the cutover at the first
       subsequent observation, never at a previous service turn. */
    s_withdrawn = UINT64_MAX;
    s_old_session = s_last_session;
    s_old_token = s_last_token;
    s_withdrawing = true;
    return ok && cancel;
}

void fb_mobile_init(const fb_mobile_options_t* options) {
    if (s_lease.client)
        withdraw();
    memset(s_clients, 0, sizeof s_clients);
    s_options = options;
    s_version = options->config_version;
    s_pending = s_withdrawing = false;
    s_now = s_withdrawn = s_last_session = s_last_token = 0;
}

void fb_mobile_close(unsigned slot) {
    if (slot >= FB_CLIENTS)
        return;
    if (s_lease.client == &s_clients[slot])
        withdraw();
    memset(&s_clients[slot], 0, sizeof s_clients[slot]);
}

/** \brief           Two independent words; all identifiers round-trip in JS. */
static uint64_t number(void) {
    uint64_t first = s_options->random();
    return 1 + ((first & 0xfffff) << 32) + s_options->random();
}

/** \brief           Never extend an existing ticket at the receive edge. */
static ticket_t issue(client_t* peer) {
    ticket_t ticket = {number(), s_now};
    peer->history[peer->next++ % TICKETS] = ticket;
    return ticket;
}

/** \brief           Match the local worker and the provisioned AP adapter. */
static bool manual(const fb_control_snapshot_t* s) {
    const fb_mobile_options_t* o = s_options;
    return s->local_manual && !s->commissioned && s->channel_mask == 15 &&
           o->motion && o->mecanum && o->radio_submit && o->pair_once &&
           !o->key && !o->local && !o->simulated && !o->submit &&
           !o->navigation && !o->configure && !strcmp(o->mode, "mobile") &&
           !strcmp(o->network, "SoftAP");
}

/** \brief           Limited local authority never extends to a gateway. */
static bool can_drive(const fb_control_snapshot_t* s) {
    if (s_options->pair_once)
        return manual(s);
    return s_options->motion && s->commissioned &&
           (s_options->submit || s->channel_mask == 15);
}

/** \brief           Keep capability independent of live supply readiness. */
static bool powered(const fb_control_snapshot_t* s) {
    return !s_options->pair_once ||
           (s->supply_ready && s->supply_mv >= FB_SUPPLY_MIN_MV);
}

/** \brief           Refresh ownership from a completed worker sample. */
static bool observe(uint64_t now, fb_control_snapshot_t* s, fb_readings_t* r) {
    bool fresh = now && now >= s_now && now < UINT64_MAX - 600000000 &&
                 fb_snapshot(s, r) && (unsigned)s->state <= FB_FAULT;
    if (!fresh) {
        memset(s, 0, sizeof *s);
        memset(r, 0, sizeof *r);
    } else {
        s_now = now;
        s_last_session = s->session;
        s_last_token = s->idle_token;
        if (s_withdrawn == UINT64_MAX)
            s_withdrawn = now;
        bool renewed = s->session != s_old_session ||
                       s->idle_token != s_old_token || !s_old_session;
        if (s->sample_us > s_withdrawn && s->disabled && !s->arm_epoch &&
            (s->state == FB_STOP || s->state == FB_FAULT ||
             (s->state == FB_IDLE && renewed)))
            s_withdrawing = false;
    }
    lease_t* l = &s_lease;
    if (!l->client)
        return fresh;
    bool lost = !fresh || !can_drive(s) || !powered(s) ||
                s->state == FB_FAULT || now >= l->expires ||
                (l->idle_span && now >= l->idle_until);
    if (l->navigation) {
        lost |= !s_options->navigating() || s->session != l->session;
    } else if (l->request) {
        lost |= s->session != l->session || s->state == FB_STOP;
        if (l->epoch) {
            lost |= s->arm_epoch != l->epoch || s->request_id != l->request ||
                    (s->state != FB_ARMED && s->state != FB_RUN);
        } else if (s->state == FB_ARMED && s->request_id == l->request &&
                   s->arm_epoch) {
            l->epoch = s->arm_epoch;
            l->last_issue = now;
        } else if (s->state != FB_IDLE) {
            lost = true;
        }
    } else if (s->state == FB_ARMED || s->state == FB_RUN ||
               (s_options->submit &&
                (s->session != l->session || s->state != FB_IDLE))) {
        lost = true;
    }
    if (lost)
        withdraw();
    return fresh;
}

/** \brief           An old disabled sample cannot confirm a later stop. */
static bool idle(const fb_control_snapshot_t* c) {
    return !s_withdrawing && c->state == FB_IDLE && c->disabled &&
           c->stationary && !c->faults && !c->arm_epoch &&
           c->sample_us > s_withdrawn &&
           !(s_options->navigating && s_options->navigating());
}

/** \brief           Match the session selected by the actual controller. */
static bool ready(const fb_control_snapshot_t* c) {
    return s_lease.client && !s_lease.request && !s_lease.navigation &&
           c->session == s_lease.session && c->idle_token && idle(c);
}

/** \brief           Match a provisioned application key in bounded time. */
static bool paired(const char* input) {
    if (s_options->pair_once)
        return s_options->pair_once(input);
    const char* key = s_options->key;
    if (!key || strlen(key) < 16 || strlen(key) > 64)
        return false;
    size_t n = strlen(input), size = strlen(key);
    unsigned diff = (unsigned)(size ^ n);
    for (size_t i = 0; i < 64; ++i)
        diff |= (unsigned)((i < size ? key[i] : 0) ^ (i < n ? input[i] : 0));
    return !diff;
}

/** \brief           Convert a bounded ticket into a production request. */
static bool window(client_t* peer, const fb_command_t* cmd, fb_request_t* r,
                   bool local_drive) {
    for (unsigned i = 0; i < TICKETS; ++i) {
        ticket_t t = peer->history[i];
        if (cmd->ticket && t.number == cmd->ticket &&
            t.issued >= s_lease.last_issue &&
            (local_drive
                 ? fb_manual_drive_window(r, t.issued, s_now)
                 : fb_command_window(r, t.issued, s_now, TTL_MS, 0, s_now))) {
            s_lease.last_issue = t.issued;
            return true;
        }
    }
    return false;
}

/** \brief           Admit network changes only while parked with no lease. */
static const char* configure(const fb_command_t* cmd,
                             const fb_control_snapshot_t* s) {
    if (!s_options->configure)
        return "UNAVAILABLE";
    if (s_lease.client || !idle(s) || s_pending)
        return "BUSY";
    if (cmd->version != s_version || s_version == UINT32_MAX)
        return "CONFLICT";
    bool ap = !strcmp(cmd->mode, "ap");
    size_t n = strlen(cmd->password);
    if ((!ap && strcmp(cmd->mode, "sta")) || !*cmd->ssid ||
        strlen(cmd->ssid) > 31 || n < 8 || n > 63)
        return "VALUE";
    if (!s_options->configure(ap, cmd->ssid, cmd->password, s_version + 1))
        return "CONFIG_FAILED";
    ++s_version;
    s_pending = true;
    return NULL;
}

/** \brief           A lease is exclusive and does not grant motion. */
static const char* claim(client_t* p, const fb_control_snapshot_t* s,
                         unsigned idle_s) {
    if (idle_s && !manual(s))
        return "UNAVAILABLE";
    uint64_t span = (uint64_t)idle_s * 1000000;
    if (s_lease.client || !idle(s) || s_pending)
        return "BUSY";
    uint64_t lease = number();
    uint64_t session = s_options->submit ? s->session : lease;
    if (!session || !submit(&(fb_mailbox_t){.session = session}))
        return "BUSY";
    s_lease = (lease_t){.client = p,
                        .number = lease,
                        .session = session,
                        .idle_span = span,
                        .idle_until = s_now + span,
                        .expires = s_now + 5000000,
                        .last_issue = s_now};
    return NULL;
}

/** \brief           Only the lease holder can enqueue a new movement. */
static const char* apply(client_t* p, const fb_command_t* cmd,
                         const fb_control_snapshot_t* s) {
    lease_t* l = &s_lease;
    if (cmd->op == FB_CLAIM)
        return claim(p, s, cmd->idle_s);
    if (p != l->client || cmd->lease != l->number)
        return "LEASE";
    if (cmd->op == FB_RELEASE || cmd->op == FB_CANCEL)
        return withdraw() ? NULL : "STOP_FAILED";
    fb_request_t r = {.session = l->session, .velocity = cmd->velocity};
    if (!window(p, cmd, &r, cmd->op == FB_DRIVE && manual(s)))
        return "EXPIRED";
    if (cmd->op == FB_GOAL) {
        if (!s_options->navigation || !s_options->navigate ||
            !s_options->navigating)
            return "UNAVAILABLE";
        if (!ready(s))
            return "NOT_READY";
        if (fabs(r.velocity.x) > 1000 || fabs(r.velocity.y) > 1000 ||
            fabs(r.velocity.yaw) > 3.141593 ||
            !s_options->navigate(false, r.velocity.x, r.velocity.y,
                                 r.velocity.yaw, r.received - r.source_age_us))
            return "NAV_REJECTED";
        l->navigation = true;
        l->expires = l->last_issue + 300000;
        return NULL;
    }
    fb_mailbox_t msg = {.session = l->session};
    if (cmd->op == FB_ARM) {
        if (!ready(s) || s->request_id == UINT64_MAX)
            return "NOT_READY";
        if (cmd->pid.kp100) {
            if (!manual(s))
                return "UNAVAILABLE";
            msg.arm_pid = cmd->pid;
        }
        if (cmd->duty_pct) {
            if (s_options->submit)
                return "UNAVAILABLE";
            if (cmd->duty_pct / 100.0 > s_board_profile.max_duty)
                return "LIMIT";
            msg.arm_duty_pct = cmd->duty_pct;
        }
        r.token = s->idle_token;
        r.seq = s->request_id >= s_now ? s->request_id + 1 : s_now;
        msg.has_enable = true;
        msg.enable = r;
        l->request = r.seq;
    } else {
        if (!l->epoch || l->epoch != cmd->epoch || l->navigation)
            return "NOT_ARMED";
        if (cmd->seq <= l->seq)
            return "SEQUENCE";
        const fb_limits_t* limits = &s_board_profile.limits;
        double linear = manual(s) ? FB_MANUAL_MPS : limits->linear_mps;
        double yaw = manual(s) ? FB_MANUAL_YAW : limits->yaw_radps;
        if ((!s_options->mecanum && r.velocity.y != 0) ||
            hypot(r.velocity.x, r.velocity.y) > linear + 1e-12 ||
            fabs(r.velocity.yaw) > yaw)
            return "LIMIT";
        r.seq = l->seq = cmd->seq;
        r.token = l->epoch;
        msg.has_drive = true;
        msg.drive = r;
    }
    if (!submit(&msg)) {
        withdraw();
        return "BUSY";
    }
    /* Expedite the worker's applied sample once per intent transition.
     * Identical heartbeats cannot postpone the first pending sequence. */
    bool moving = r.velocity.x || r.velocity.y || r.velocity.yaw;
    if (msg.has_drive && manual(s) && moving != l->moving) {
        l->moving = moving;
        l->edge_seq = cmd->seq;
    }
    /* Zero heartbeats never reset the independent operator idle timer. */
    if (l->idle_span && (msg.has_enable || moving))
        l->idle_until = s_now + l->idle_span;
    l->expires = r.deadline;
    return NULL;
}

/** \brief           Require individual authentication even on a private AP. */
static const char* handle(client_t* p, const fb_command_t* cmd,
                          const fb_control_snapshot_t* s, bool fresh) {
    if (cmd->op == FB_HELLO) {
        if (p->session)
            return "SESSION";
        p->session = number();
        p->trusted = s_options->local && !s_options->key;
    } else if (!p->session || p->session != cmd->session) {
        return "SESSION";
    }
    if (cmd->id <= p->id)
        return "SEQUENCE";
    p->id = cmd->id;
    switch (cmd->op) {
        case FB_INFO:
        case FB_HELLO:
            return NULL;
        case FB_SYNC:
            if (s_lease.idle_span && !s_lease.request && s_lease.client == p) {
                fb_request_t heartbeat = {0};
                if (window(p, cmd, &heartbeat, false))
                    s_lease.expires = s_lease.last_issue + 5000000;
            }
            if (s_lease.navigation && s_lease.client == p) {
                fb_request_t heartbeat = {0};
                if (window(p, cmd, &heartbeat, false))
                    s_lease.expires = s_lease.last_issue + 300000;
            }
            return fresh ? NULL : "STALE";
        case FB_AUTH:
            if (p->failures >= 3 || !paired(cmd->key)) {
                if (p->failures < 3)
                    ++p->failures;
                return "AUTH";
            }
            p->trusted = true;
            return NULL;
        default:
            break;
    }
    if (!p->trusted)
        return "AUTH";
    if (cmd->op == FB_SOFT_STOP && s_options->submit && !s_options->motion)
        return "OBSERVE_ONLY";
    if (cmd->op == FB_SOFT_STOP)
        return withdraw() ? NULL : "STOP_FAILED";
    if (!fresh)
        return "STALE";
    if (cmd->op == FB_CONFIG)
        return configure(cmd, s);
    if (!can_drive(s))
        return "OBSERVE_ONLY";
    if (!powered(s))
        return "POWER";
    const char* error = apply(p, cmd, s);
    if (error && s_lease.client == p && cmd->op == FB_DRIVE)
        withdraw();
    return error;
}

typedef struct {
    char* bytes;
    size_t used;
} writer_t;

/** \brief           Never emit a truncated response. */
static void add(writer_t* w, const char* fmt, ...) {
    if (w->used >= FB_OUTPUT)
        return;
    va_list args;
    va_start(args, fmt);
    size_t space = FB_OUTPUT - w->used;
    int n = vsnprintf(w->bytes + w->used, space, fmt, args);
    va_end(args);
    w->used = n < 0 || (size_t)n >= space ? FB_OUTPUT : w->used + (size_t)n;
}

/** \brief           Represent a boolean without a quoted string. */
static const char* bit(bool value) {
    return value ? "true" : "false";
}

/** \brief           Finish one bounded object. */
static size_t finish(writer_t* w) {
    add(w, "}");
    return w->used >= FB_OUTPUT ? 0 : w->used;
}

/** \brief           Emit a stamp from this connection only. */
static void stamp(writer_t* w, client_t* p) {
    ticket_t t = issue(p);
    add(w, ",\"ticket\":%" PRIu64 ",\"issued_us\":%" PRIu64, t.number,
        t.issued);
}

/** \brief           Options and their safe ASCII identifiers belong to port. */
static void info(writer_t* w, client_t* peer, const fb_control_snapshot_t* s) {
    const fb_mobile_options_t* o = s_options;
    add(w,
        ",\"name\":\"%s\",\"mode\":\"%s\",\"network\":\"%s\","
        "\"firmware\":\"4.0.0\",\"auth_required\":%s,\"authenticated\":%s,"
        "\"motion\":%s,\"commissioned\":%s,\"manual\":%s,\"mecanum\":%s,"
        "\"navigation\":%s,\"configurable\":%s,\"config_version\":%u,"
        "\"simulated\":%s,\"linear\":%.6g,\"yaw\":%.7g",
        o->name, o->mode, o->network, bit(!o->local || o->key),
        bit(peer->trusted), bit(can_drive(s)), bit(s->commissioned),
        bit(manual(s)), bit(o->mecanum), bit(o->navigation),
        bit(o->configure != NULL), (unsigned)s_version, bit(o->simulated),
        manual(s) ? FB_MANUAL_MPS : s_board_profile.limits.linear_mps,
        manual(s) ? FB_MANUAL_YAW : s_board_profile.limits.yaw_radps);
    if (manual(s)) {
        add(w, ",\"idle_s\":120,\"drive_ttl_ms\":%u",
            (unsigned)(FB_MANUAL_DRIVE_US / 1000));
        const fb_pid_t p = FB_MANUAL_PID;
        add(w, ",\"pid_default\":[%u,%u,%u]", p.kp100, p.ki100, p.kd1000);
    }
    if (!o->submit && s_board_profile.max_duty >= .01)
        add(w, ",\"max_duty_pct\":%u",
            (unsigned)(100 * s_board_profile.max_duty));
}

size_t fb_mobile_frame(unsigned slot, const char* input, size_t len,
                       uint64_t now, char* out) {
    if (slot >= FB_CLIENTS)
        return 0;
    client_t* p = &s_clients[slot];
    fb_control_snapshot_t s;
    fb_readings_t sensors;
    bool fresh = observe(now, &s, &sensors);
    fb_command_t cmd;
    const char* error = fb_decode(input, len, &cmd);
    if (!error)
        error = handle(p, &cmd, &s, fresh);
    const char* type = error                                     ? "ERROR"
                       : cmd.op == FB_HELLO || cmd.op == FB_INFO ? "DEVICE_INFO"
                       : cmd.op == FB_SYNC                       ? "TIME_SYNC"
                                                                 : "ACK";
    writer_t w = {out, 0};
    add(&w, "{\"v\":1,\"type\":\"%s\",\"id\":%u,\"session\":%" PRIu64, type,
        (unsigned)cmd.id, p->session);
    if (error)
        add(&w, ",\"code\":\"%s\"", error);
    else if (cmd.op == FB_INFO || cmd.op == FB_HELLO)
        info(&w, p, &s);
    else {
        add(&w, ",\"op\":\"%s\",\"lease\":%" PRIu64, cmd.type,
            s_lease.client == p ? s_lease.number : (uint64_t)0);
        if (cmd.op == FB_CONFIG)
            add(&w, ",\"config_version\":%u,\"pending\":true",
                (unsigned)s_version);
        stamp(&w, p);
    }
    return finish(&w);
}

/** \brief           Never format NaN, infinity or an invalid measurement. */
static void vector(writer_t* w, const char* name, const double* a, unsigned n,
                   bool valid) {
    add(w, ",\"%s\":", name);
    for (unsigned i = 0; i < n; ++i)
        valid = valid && isfinite(a[i]);
    if (!valid) {
        add(w, "null");
        return;
    }
    for (unsigned i = 0; i < n; ++i)
        add(w, "%s%.7g", i ? "," : "[", a[i]);
    add(w, "]");
}

/** \brief           Keep independent sensor ages and acquisition validity. */
static void measurements(writer_t* w, const fb_control_snapshot_t* s,
                         const fb_readings_t* r, bool fresh) {
    bool imu =
        fresh && !fb_sample_status(r->imu_status, r->imu_us, s_now, 50000);
    bool sonar =
        fresh && !fb_sample_status(r->sonar_status, r->sonar_us, s_now, 250000);
    double accel[] = {r->accel[0], r->accel[1], r->accel[2]};
    double gyro[] = {r->gyro[0], r->gyro[1], r->gyro[2]};
    double pose[] = {s->pose.x, s->pose.y, s->pose.yaw};
    double twist[] = {s->twist.x, s->twist.y, s->twist.yaw};
    vector(w, "pose", pose, 3, s->commissioned && s->odom_valid);
    bool velocity = s->commissioned || manual(s);
    vector(w, "twist", twist, 3, velocity && s->odom_valid);
    vector(w, "target", s->target, 4, fresh && velocity && !s_options->submit);
    vector(w, "wheel", s->measured, 4, velocity && s->valid == 15);
    vector(w, "duty", s->duty, 4,
           fresh && !s_options->submit && !s->off_failed);
    vector(w, "gyro", gyro, 3, imu);
    vector(w, "accel", accel, 3, imu);
    add(w, ",\"counts\":");
    if (fresh && s->valid == 15)
        add(w, "[%u,%u,%u,%u]", (unsigned)s->counts[0], (unsigned)s->counts[1],
            (unsigned)s->counts[2], (unsigned)s->counts[3]);
    else
        add(w, "null");
    if (fresh && s->supply_mv)
        add(w, ",\"battery_v\":%.3f", s->supply_mv / 1000.);
    else
        add(w, ",\"battery_v\":null");
    if (s_options->pair_once) {
        add(w,
            ",\"supply_ready\":%s,\"supply_min_v\":%.1f,"
            "\"no_progress\":%u,\"high_ms\":%u",
            bit(fresh && powered(s)), FB_SUPPLY_MIN_MV / 1000., s->no_progress,
            (unsigned)(s->high_us / 1000));
        if (s->reason == FB_STALLED && s->stall.driven_us)
            add(w,
                ",\"stall\":{\"ms\":%u,\"pwm_pct\":%.1f,\"input_v\":%.3f,"
                "\"target_mps\":%.5f}",
                (unsigned)(s->stall.driven_us / 1000),
                (unsigned)(fabs(s->stall.duty) * FB_DUTY_TICKS) *
                    (100. / FB_DUTY_TICKS),
                s->stall.supply_mv / 1000., s->stall.target_mps);
    }
    add(w, ",\"imu_us\":%" PRIu64 ",\"sonar_us\":%" PRIu64 ",\"range_m\":",
        r->imu_us, r->sonar_us);
    if (sonar && isfinite(r->range_m))
        add(w, "%.6g", (double)r->range_m);
    else
        add(w, "null");
}

size_t fb_mobile_poll(unsigned slot, uint64_t now, char* out) {
    if (slot >= FB_CLIENTS || !s_clients[slot].session)
        return 0;
    client_t* p = &s_clients[slot];
    fb_control_snapshot_t s;
    fb_readings_t r;
    bool fresh = observe(now, &s, &r);
    bool fault = s.faults && p->faults != s.faults;
    unsigned change = (unsigned)s.state | (ready(&s) ? 16 : 0) |
                      (fresh ? 32 : 0) | (s_lease.client == p ? 64 : 0);
    bool edge = s_lease.client == p && s_lease.edge_seq && s.state == FB_RUN &&
                s.last_seq >= s_lease.edge_seq &&
                (s_lease.moving || (s.disabled && !s.write_mask));
    if (edge)
        s_lease.edge_seq = 0;
    if (!fault && !edge && change == p->change && now >= p->published &&
        now - p->published < 100000)
        return 0;
    p->change = change;
    p->published = now;
    p->faults = s.faults;
    bool mine = s_lease.client == p;
    fb_source_t source = s_lease.navigation ? FB_SOURCE_ROS_NAVIGATION
                         : s_lease.client   ? FB_SOURCE_MOBILE_WIFI
                         : s.arm_epoch && !s_withdrawing ? FB_SOURCE_ROS_TELEOP
                                                         : FB_SOURCE_NONE;
    static const char* const s_sources[] = {"NONE",           "MOBILE_WIFI",
                                            "MOBILE_BLE",     "ROS_TELEOP",
                                            "ROS_NAVIGATION", "SERVICE"};
    const char* owner = s_sources[source];
    writer_t w = {out, 0};
    add(&w,
        "{\"v\":1,\"type\":\"%s\",\"session\":%" PRIu64
        ",\"fresh\":%s,\"state\":\"%s\",\"reason\":%u,"
        "\"commissioned\":%s,\"manual\":%s,\"disabled\":%s,\"mine\":%s,"
        "\"owner\":\"%s\",\"lease\":%" PRIu64 ",\"ready\":%s,"
        "\"arm_epoch\":%" PRIu64 ",\"last_seq\":%" PRIu64,
        fault ? "FAULT" : "TELEMETRY", p->session, bit(fresh),
        fresh ? s_states[s.state] : "STALE", (unsigned)s.reason,
        bit(s.commissioned), bit(manual(&s)), bit(s.disabled), bit(mine), owner,
        mine ? s_lease.number : (uint64_t)0, bit(mine && ready(&s)),
        mine ? s_lease.epoch : (uint64_t)0, s.last_seq);
    add(&w,
        ",\"sample_us\":%" PRIu64 ",\"cycle\":%u,\"worst_us\":%u,"
        "\"missed\":%u,\"timing_faults\":%u,\"off_failures\":%u,"
        "\"off_failed\":%s,\"failed_wheel\":%u,\"faults\":%u,"
        "\"write_mask\":%u,\"fault_write_mask\":%u,\"mecanum\":%s,"
        "\"timing_failed\":%s",
        s.sample_us, (unsigned)s.cycle, (unsigned)s.worst_us,
        (unsigned)s.missed, (unsigned)s.timing_faults, (unsigned)s.off_failures,
        bit(s.off_failed), s.failed_wheel, (unsigned)s.faults, s.write_mask,
        s.fault_write_mask, bit(s_options->mecanum), bit(s.timing_failed));
    if (s_options->local)
        add(&w, ",\"heap\":null,\"largest\":null,\"stack\":null");
    else
        add(&w, ",\"heap\":%u,\"largest\":%u,\"stack\":%u", s_options->heap,
            s_options->largest, s_options->stack);
    add(&w, ",\"stationary\":%s,\"withdrawing\":%s",
        bit(fresh && s.stationary && s.disabled), bit(s_withdrawing));
    if (fresh && !s_options->submit && s.arm_epoch && s.duty_limit > 0 &&
        s.duty_limit <= s_board_profile.max_duty)
        add(&w, ",\"duty_limit_pct\":%.6g", 100 * s.duty_limit);
    if (fresh && manual(&s) && s.arm_epoch && fb_pid_valid(s.pid))
        add(&w, ",\"pid\":[%u,%u,%u]", s.pid.kp100, s.pid.ki100, s.pid.kd1000);
    if (mine && s_lease.idle_span)
        add(&w, ",\"idle_left_s\":%u",
            (unsigned)((s_lease.idle_until - now + 999999) / 1000000));
    measurements(&w, &s, &r, fresh);
    if (fresh)
        stamp(&w, p);
    return finish(&w);
}
