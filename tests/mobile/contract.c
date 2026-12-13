/**
 * \file            contract.c
 * \brief           Deterministic transaction edges, codec and mailbox races.
 * \author          FishBot maintainers
 * \version         4.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */
#include "codec.h"
#include "mailbox.h"
#include "plant.h"
#include <assert.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

static fb_control_snapshot_t s_frame;
static uint64_t s_time = 1000000;
static unsigned s_configured;
static char s_reply[FB_OUTPUT];

/** \brief           Supply exact observed events to the admission boundary. */
bool fb_snapshot(fb_control_snapshot_t* c, fb_readings_t* r) {
    *c = s_frame;
    c->sample_us = s_time;
    *r = (fb_readings_t){.sonar_status = FB_NO_DEVICE,
                         .imu_status = FB_NO_DEVICE};
    return true;
}

/** \brief           Seeded sequence, never linked into a transport. */
static uint32_t next(void) {
    static uint32_t s_seed = 35;
    return s_seed = 1664525u * s_seed + 1013904223u;
}

/** \brief           Confirm compare-and-swap arguments and one invocation. */
static bool update(bool ap, const char* ssid, const char* key,
                   uint32_t version) {
    assert(!ap && !strcmp(ssid, "lab") && strlen(key) == 8 && version == 8);
    ++s_configured;
    return true;
}

/** \brief           Look up one integer in an encoded test result. */
static uint64_t field(const char* key) {
    const char* hit = strstr(s_reply, key);
    uint64_t value;
    assert(hit && sscanf(hit + strlen(key), "%" SCNu64, &value) == 1);
    return value;
}

/** \brief           Check exactly one response at a controlled time. */
static void send(unsigned id, uint64_t session, const char* type,
                 const char* extra, const char* expected) {
    char input[FB_INPUT], link[64] = {0};
    if (session)
        snprintf(link, sizeof link, ",\"session\":%" PRIu64, session);
    int n =
        snprintf(input, sizeof input, "{\"v\":1,\"id\":%u,\"type\":\"%s\"%s%s}",
                 id, type, link, extra);
    assert(n > 0 && n < FB_INPUT);
    assert(fb_mobile_frame(0, input, (size_t)n, s_time, s_reply));
    assert(strstr(s_reply, expected));
}

/** \brief           Exercise immutable expiry, acknowledgement and config. */
static void service(void) {
    static fb_mobile_options_t s_opts = {.name = "tester",
                                         .mode = "host",
                                         .network = "loopback",
                                         .local = true,
                                         .motion = true,
                                         .config_version = 7,
                                         .configure = update,
                                         .random = next};
    s_frame = (fb_control_snapshot_t){.state = FB_IDLE,
                                      .disabled = true,
                                      .stationary = true,
                                      .commissioned = true};
    fb_mobile_init(&s_opts);
    send(1, 0, "HELLO", "", "DEVICE_INFO");
    uint64_t peer = field("\"session\":");
    send(2, peer, "CLAIM_CONTROL", "", "ACK");
    uint64_t lease = field("\"lease\":");
    fb_mailbox_t m;
    fb_mailbox_take(&m);
    assert(m.session == lease && m.revoke);
    s_frame.session = lease;
    s_frame.idle_token = 123;
    char owner[144];
    snprintf(owner, sizeof owner, ",\"lease\":%" PRIu64 ",\"ticket\":%" PRIu64,
             lease, field("\"ticket\":"));
    s_time += 150000;
    send(3, peer, "ARM", owner, "EXPIRED");
    send(4, peer, "TIME_SYNC", "", "issued_us");
    snprintf(owner, sizeof owner, ",\"lease\":%" PRIu64 ",\"ticket\":%" PRIu64,
             lease, field("\"ticket\":"));
    uint64_t original = s_time;
    s_time += 79000;
    send(5, peer, "ARM", owner, "ACK");
    fb_mailbox_take(&m);
    assert(m.has_enable && m.enable.token == 123 &&
           m.enable.deadline == original + 150000 &&
           m.enable.source_age_us == 79000);
    send(6, peer, "ARM", owner, "NOT_READY");
    strcat(owner, ",\"arm_epoch\":1,\"seq\":1,\"vx\":0,\"vy\":0,\"wz\":0");
    send(7, peer, "DRIVE", owner, "NOT_ARMED");
    fb_mailbox_take(&m);
    assert(m.revoke && !m.has_drive);
    s_time++;
    const char* config = ",\"mode\":\"sta\",\"config_version\":7,"
                         "\"ssid\":\"lab\",\"password\":\"testdata\"";
    send(8, peer, "CONFIG", config, "BUSY");
    s_time++;
    send(9, peer, "CONFIG", config, "BUSY");
    s_frame.session = s_frame.idle_token = 0;
    s_time++;
    send(10, peer, "CONFIG", config, "pending");
    send(10, peer, "CONFIG", config, "SEQUENCE");
    send(11, peer, "CONFIG", config, "BUSY");
    assert(s_configured == 1);
    fb_mobile_close(0);
    send(12, peer, "CLAIM_CONTROL", "", "SESSION");
    fb_mobile_init(&s_opts);
    send(1, 0, "HELLO", "", "DEVICE_INFO");
    peer = field("\"session\":");
    s_time++;
    send(2, peer, "CLAIM_CONTROL", "", "ACK");
    fb_mailbox_take(&m);
    s_frame.session = m.session;
    s_frame.idle_token = 323;
    send(3, peer, "TIME_SYNC", "", "issued_us");
    s_time += 50000;
    fb_mobile_close(0);
    fb_mailbox_take(&m);
    assert(m.revoke);
    send(1, 0, "HELLO", "", "DEVICE_INFO");
    peer = field("\"session\":");
    s_time++;
    send(2, peer, "CLAIM_CONTROL", "", "BUSY");
    s_frame.session = s_frame.idle_token = 0;
    s_time++;
    send(3, peer, "CLAIM_CONTROL", "", "ACK");
    s_time--;
    send(4, peer, "TIME_SYNC", "", "STALE");
    fb_mailbox_take(&m);
    assert(m.revoke && !m.session);
    fb_mobile_close(0);
}

/** \brief           Apply input mutations including embedded NUL bytes. */
static void codec(void) {
    fb_command_t c;
    const char* bad[] = {
        "",
        "[]",
        "{}",
        "{\"v\":1,\"type\":\"HELLO\",\"id\":1}0",
        "{\"v\":1,\"type\":\"HELLO\",\"id\":1,\"v\":1}",
        "{\"v\":1,\"type\":\"HELLO\",\"id\":01}",
        "{\"v\":1,\"type\":\"HELLO\",\"id\":1,\"extra\":null}",
        "{\"v\":1,\"type\":\"HELLO\",\"id\":4294967296}",
        "{\"v\":1,\"type\":\"HELLO\",\"id\":1e0}",
        "{\"v\":2,\"type\":\"HELLO\",\"id\":1}",
        "{\"v\":1,\"type\":\"ARM\",\"id\":1}",
        "{\"v\":1,\"type\":\"STOP\",\"id\":1,\"session\":9007199254740992}",
        "{\"vx\":1e999}",
        "{\"vx\":NaN}",
        "{\"vx\":.1}",
        "{\"vx\":+1}",
        "{\"vx\":0x1}",
        "{\"vx\":1.}",
        "{\"vx\":1e-}",
        "{\"vx\":-Infinity}"};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i)
        assert(fb_decode(bad[i], strlen(bad[i]), &c));
    const char* ok = "{\"id\":4294967295,\"type\":\"HELLO\",\"v\":1}";
    assert(!fb_decode(ok, strlen(ok), &c) && c.id == UINT32_MAX);
    assert(fb_decode(ok, strlen(ok) + 1, &c));
    char data[FB_INPUT + 1];
    for (unsigned i = 0; i < 20000; ++i) {
        size_t n = next() % (sizeof data + 1);
        for (size_t k = 0; k < n; ++k)
            data[k] = (char)(next() >> 24);
        (void)fb_decode(data, n, &c);
    }
}

/** \brief           Submit one pending velocity from a concurrent producer. */
static void* post(void* ptr) {
    fb_mobile_submit(ptr);
    return NULL;
}

/** \brief           Withdrawal wins regardless of scheduling order. */
static void race(void) {
    fb_mailbox_t m;
    fb_link_session(44);
    fb_mailbox_take(&m);
    for (unsigned i = 0; i < 250; ++i) {
        fb_mailbox_t claim = {.session = 55}, revoke = {.revoke = true};
        fb_mailbox_t drive = {
            .session = 55,
            .has_drive = true,
            .drive = {.session = 55, .token = 1, .seq = i + 1}};
        assert(fb_mobile_submit(&claim));
        fb_mailbox_take(&m);
        assert(m.revoke && m.session == 55);
        fb_link_session(44);
        fb_link_enable(&(fb_request_t){.session = 44, .seq = 1});
        fb_link_drive(&(fb_request_t){.session = 44, .seq = 1});
        fb_mailbox_take(&m);
        assert(m.session == 55 && !m.has_enable && !m.has_drive);
        pthread_t t;
        assert(!pthread_create(&t, NULL, post, &drive));
        assert(fb_mobile_submit(&revoke));
        assert(!pthread_join(t, NULL));
        assert(fb_mailbox_cancelled(NULL));
        assert(!fb_mobile_submit(&claim));
        fb_mailbox_take(&m);
        assert(m.session == 44 && m.revoke && !m.has_drive && !m.has_enable);
    }
    fb_link_session(0);
    fb_mailbox_take(&m);
}

/** \brief           Revoke between consumption and actuator submission. */
static void after_take(void) {
    fb_plant_t p;
    fb_plant_init(&p, true, 42);
    p.revoked = fb_mailbox_cancelled;
    fb_mailbox_t m = {.session = 77};
    assert(fb_mobile_submit(&m));
    fb_mailbox_take(&m);
    assert(m.revoke);
    m.revoke = false;
    for (unsigned i = 0; i < 14; ++i)
        fb_plant_step(&p, &m);
    assert(p.control.state == FB_IDLE && p.control.idle_token);
    fb_request_t r = {.session = 77,
                      .token = p.control.idle_token,
                      .seq = 1,
                      .received = p.now,
                      .deadline = p.now + 150000};
    m.has_enable = true;
    m.enable = r;
    assert(fb_mobile_submit(&m));
    fb_mailbox_take(&m);
    fb_plant_step(&p, &m);
    assert(p.control.state == FB_ARMED);
    r.token = p.control.arm_epoch;
    r.velocity.x = .1;
    r.received = p.clock_us;
    r.seq++;
    m = (fb_mailbox_t){.session = 77, .has_drive = true, .drive = r};
    for (unsigned i = 0; i < 20; ++i) {
        m.drive.received = p.clock_us;
        m.drive.deadline = p.clock_us + 150000;
        ++m.drive.seq;
        assert(fb_mobile_submit(&m));
        fb_mailbox_take(&m);
        fb_plant_step(&p, &m);
        assert(p.control.state == FB_RUN && p.commits == 4);
    }
    m.drive.received = p.clock_us;
    ++m.drive.seq;
    assert(fb_mobile_submit(&m));
    fb_mailbox_take(&m);
    assert(m.has_drive && !m.revoke);
    assert(fb_mobile_submit(&(fb_mailbox_t){.revoke = true}));
    fb_plant_step(&p, &m);
    assert(p.commits == 0 && p.control.state == FB_STOP && p.control.disabled);
    fb_mailbox_take(&m);
    assert(m.revoke);
}

/** \brief           Run deterministic gates without physical I/O. */
int main(void) {
    codec();
    service();
    race();
    after_take();
    puts("PASS live revoke after mailbox take, no actuator commit");
    printf("PASS mobile codec 20000 samples, expiry, config, 250 races\n");
    return 0;
}
