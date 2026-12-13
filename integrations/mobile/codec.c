/**
 * \file            codec.c
 * \brief           Exact field sets and numeric grammar without a JSON DOM.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */
#include "codec.h"
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
    V,
    TYPE,
    ID,
    SESSION,
    KEY,
    LEASE,
    TICKET,
    EPOCH,
    SEQ,
    VX,
    VY,
    WZ,
    VERSION,
    MODE,
    SSID,
    PASSWORD,
    DUTY_PCT,
    KP100,
    KI100,
    KD1000,
    IDLE_S,
    X,
    Y,
    YAW,
    FIELDS
};

#define BIT(n) (1u << (n))
#define BASE   (BIT(V) | BIT(TYPE) | BIT(ID))
#define LINK   (BASE | BIT(SESSION))
#define OWNER  (LINK | BIT(LEASE))
#define TIMED  (OWNER | BIT(TICKET))

static const char* const s_fields[FIELDS] = {"v",
                                             "type",
                                             "id",
                                             "session",
                                             "key",
                                             "lease",
                                             "ticket",
                                             "arm_epoch",
                                             "seq",
                                             "vx",
                                             "vy",
                                             "wz",
                                             "config_version",
                                             "mode",
                                             "ssid",
                                             "password",
                                             "duty_pct",
                                             "kp100",
                                             "ki100",
                                             "kd1000",
                                             "idle_s",
                                             "x",
                                             "y",
                                             "yaw"};

static const struct {
    const char* type;
    unsigned mask;
} s_commands[] = {[FB_HELLO] = {"HELLO", BASE},
                  [FB_INFO] = {"DEVICE_INFO", LINK},
                  [FB_AUTH] = {"AUTH", LINK | BIT(KEY)},
                  [FB_SYNC] = {"TIME_SYNC", LINK},
                  [FB_CLAIM] = {"CLAIM_CONTROL", LINK},
                  [FB_ARM] = {"ARM", TIMED},
                  [FB_DRIVE] = {"DRIVE", TIMED | BIT(EPOCH) | BIT(SEQ) |
                                             BIT(VX) | BIT(VY) | BIT(WZ)},
                  [FB_RELEASE] = {"RELEASE", OWNER},
                  [FB_SOFT_STOP] = {"STOP", LINK},
                  [FB_CONFIG] = {"CONFIG", LINK | BIT(VERSION) | BIT(MODE) |
                                               BIT(SSID) | BIT(PASSWORD)},
                  [FB_GOAL] = {"NAV_GOAL", TIMED | BIT(X) | BIT(Y) | BIT(YAW)},
                  [FB_CANCEL] = {"NAV_CANCEL", OWNER}};

/** \brief           Accept only the four JSON whitespace characters. */
static char* space(char* p) {
    return p + strspn(p, " \r\n\t");
}

/** \brief           Restrict strings to visible ASCII with no escape forms. */
static char* string(char** cursor) {
    char* p = *cursor;
    if (*p != '"')
        return NULL;
    char* start = ++p;
    while (*p >= 32 && *p <= 126 && *p != '"' && *p != '\\')
        ++p;
    if (*p != '"')
        return NULL;
    *p = 0;
    *cursor = p + 1;
    return start;
}

/** \brief           Keep integers exact and reject partial JSON numbers. */
static bool number(char** cursor, bool real, double* result) {
    char* start = *cursor;
    char* p = start;
    if (real && *p == '-')
        ++p;
    size_t n = strspn(p, "0123456789");
    if (!n || (n > 1 && *p == '0'))
        return false;
    p += n;
    if (real && *p == '.') {
        ++p;
        n = strspn(p, "0123456789");
        if (!n)
            return false;
        p += n;
    }
    if (real && (*p == 'e' || *p == 'E')) {
        ++p;
        if (*p == '+' || *p == '-')
            ++p;
        n = strspn(p, "0123456789");
        if (!n)
            return false;
        p += n;
    }
    if (p - start > 32)
        return false;
    errno = 0;
    *result = strtod(start, cursor);
    return *cursor == p && !errno && isfinite(*result) &&
           (real || *result <= 9007199254740991.);
}

/** \brief           Parse exactly one value for each declared key. */
static bool field(char** p, unsigned index, fb_command_t* c, double* values) {
    const char** dest = NULL;
    switch (index) {
        case TYPE:
            dest = &c->type;
            break;
        case KEY:
            dest = &c->key;
            break;
        case MODE:
            dest = &c->mode;
            break;
        case SSID:
            dest = &c->ssid;
            break;
        case PASSWORD:
            dest = &c->password;
            break;
        default:
            return number(p, (index >= VX && index <= WZ) || index >= X,
                          &values[index]);
    }
    *dest = string(p);
    return *dest != NULL;
}

const char* fb_decode(const char* bytes, size_t size, fb_command_t* cmd) {
    memset(cmd, 0, sizeof *cmd);
    if (!size || size > FB_INPUT || memchr(bytes, 0, size))
        return "SIZE";
    memcpy(cmd->text, bytes, size);
    char* p = space(cmd->text);
    if (*p != '{')
        return "JSON";
    double value[FIELDS] = {0};
    unsigned mask = 0;
    for (;;) {
        p = space(p + 1);
        const char* name = string(&p);
        if (!name)
            return "JSON";
        unsigned i = 0;
        while (i < FIELDS && strcmp(name, s_fields[i]))
            ++i;
        if (i == FIELDS || (mask & BIT(i)))
            return "FIELD";
        mask |= BIT(i);
        p = space(p);
        if (*p != ':')
            return "JSON";
        p = space(p + 1);
        if (!field(&p, i, cmd, value))
            return "VALUE";
        p = space(p);
        if (*p != ',')
            break;
    }
    if (*p != '}' || *space(p + 1) || !cmd->type)
        return "JSON";
    if (!value[ID] || value[ID] > UINT32_MAX || value[SEQ] > UINT32_MAX ||
        value[VERSION] > UINT32_MAX)
        return "RANGE";
    cmd->id = (uint32_t)value[ID];
    if (value[V] != 1)
        return "VERSION";
    unsigned op = 0;
    while (op <= FB_CANCEL && strcmp(cmd->type, s_commands[op].type))
        ++op;
    if (op == FB_SYNC)
        mask &= ~BIT(TICKET);
    if (op == FB_CLAIM && (mask & BIT(IDLE_S))) {
        if (value[IDLE_S] != 30 && value[IDLE_S] != 120 &&
            value[IDLE_S] != 300 && value[IDLE_S] != 600)
            return "VALUE";
        cmd->idle_s = (unsigned)value[IDLE_S];
        mask &= ~BIT(IDLE_S);
    }
    if (op == FB_ARM && (mask & BIT(DUTY_PCT))) {
        if (value[DUTY_PCT] < 1 || value[DUTY_PCT] > 100)
            return "RANGE";
        cmd->duty_pct = (unsigned)value[DUTY_PCT];
        mask &= ~BIT(DUTY_PCT);
    }
    unsigned gains = BIT(KP100) | BIT(KI100) | BIT(KD1000);
    if (op == FB_ARM && (mask & gains) == gains) {
        if (value[KP100] > UINT32_MAX || value[KI100] > UINT32_MAX ||
            value[KD1000] > UINT32_MAX)
            return "RANGE";
        cmd->pid = (fb_pid_t){(unsigned)value[KP100], (unsigned)value[KI100],
                              (unsigned)value[KD1000]};
        if (!fb_pid_valid(cmd->pid))
            return "RANGE";
        mask &= ~gains;
    }
    if (op > FB_CANCEL || s_commands[op].mask != mask)
        return "FIELD";
    cmd->op = (fb_operation_t)op;
    cmd->session = (uint64_t)value[SESSION];
    cmd->lease = (uint64_t)value[LEASE];
    cmd->ticket = (uint64_t)value[TICKET];
    cmd->epoch = (uint64_t)value[EPOCH];
    cmd->seq = (uint32_t)value[SEQ];
    cmd->version = (uint32_t)value[VERSION];
    unsigned k = op == FB_GOAL ? X : VX;
    cmd->velocity = (fb_planar_t){value[k], value[k + 1], value[k + 2]};
    return NULL;
}
