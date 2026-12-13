/**
 * \file            owner_test.c
 * \brief           Exercise the real network worker and executor callbacks.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "app.h"
#include "fishbot_interfaces/msg/drive_command.h"
#include "fishbot_interfaces/msg/feedback.h"
#include "fishbot_interfaces/msg/permit.h"
#include "mock_sdk.h"
#include "network.h"
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#define FB_EPOCH INT64_C(1000000000000)

static const char *s_case, *s_group;
static jmp_buf s_end;
static void (*s_worker)(void*);
static esp_event_handler_t s_up, s_down;
static struct {
    void* storage;
    void (*callback)(const void*);
} s_topics[2];
static int64_t s_now = 1000;
static unsigned s_level, s_connects, s_attempts, s_spins, s_syncs, s_closes;
static unsigned s_admits, s_stops, s_drives, s_enables, s_messages, s_sent;
static unsigned s_seen[FB_LINK_RECONNECTING + 1];
static uint64_t s_active, s_first;
static bool s_hit, s_nvs, s_lost, s_ended, s_synced;
static fb_link_t s_link;
static esp_netif_t s_netif;

/** \brief           Select one deterministic scenario per process. */
static bool test(const char* name) {
    return !strcmp(s_case, name);
}

static bool group(const char* name) {
    return !strcmp(s_group, name);
}

int fb_test_fail(const char* label) {
    if (test(label)) {
        s_hit = true;
        return 1;
    }
    return 0;
}

int fb_test_acquire(unsigned level, const char* label) {
    assert(s_level + 1 == level);
    if (level == FB_OPTIONS)
        ++s_attempts;
    if (fb_test_fail(label))
        return 1;
    s_level = level;
    return 0;
}

/** \brief           No live permission may outlast the first finalizer. */
int fb_test_release(unsigned level, const char* label) {
    assert(s_level == level && !s_active);
    if (level == FB_START && group("shutdown")) {
        /* An already queued GOT_IP may be delivered as teardown starts. */
        s_up(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, NULL);
        assert(!fb_network_online(0));
    }
    if (fb_test_fail(label) && group("shutdown"))
        return 1;
    --s_level;
    return test(label);
}

void fb_test_log(bool released) {
    assert(released == !group("shutdown"));
    ++s_closes;
}

int64_t esp_timer_get_time(void) {
    return s_now;
}

int nvs_open(const char* space, unsigned mode, nvs_handle_t* handle) {
    assert(!strcmp(space, "fishbot") && mode == NVS_READONLY && !s_nvs);
    if (fb_test_fail("open"))
        return 1;
    s_nvs = true;
    *handle = 1;
    return 0;
}

int nvs_get_str(nvs_handle_t handle, const char* key, char* value,
                size_t* size) {
    assert(handle == 1 && s_nvs);
    if (fb_test_fail(key))
        return 1;
    const char* v;
    if (!strcmp(key, "ssid"))
        v = fb_test_fail("blank") ? "" : "lab";
    else if (!strcmp(key, "agent"))
        v = fb_test_fail("invalid") ? "invalid" : "192.0.2.1";
    else {
        assert(!strcmp(key, "wifi_key"));
        v = fb_test_fail("short") ? "test" : "synthetic";
    }
    assert(strlen(v) < *size);
    *size = strlen(v) + 1;
    memcpy(value, v, *size);
    return 0;
}

void nvs_close(nvs_handle_t handle) {
    assert(s_nvs && handle == 1);
    s_nvs = false;
}

esp_netif_t* esp_netif_new(const esp_netif_config_t* cfg) {
    assert(!s_nvs && *cfg);
    return fb_test_acquire(FB_NETIF, "netif") ? NULL : &s_netif;
}

void esp_netif_destroy(esp_netif_t* netif) {
    assert(netif == &s_netif && !fb_test_release(FB_NETIF, "destroy"));
}

int esp_wifi_set_config(unsigned iface, const wifi_config_t* cfg) {
    assert(iface == WIFI_IF_STA && !strcmp((const char*)cfg->sta.ssid, "lab"));
    return fb_test_fail("config");
}

int esp_event_handler_register(esp_event_base_t base, int32_t id,
                               esp_event_handler_t handler, void* arg) {
    assert(!arg);
    if (base == WIFI_EVENT) {
        assert(id == WIFI_EVENT_STA_DISCONNECTED);
        if (fb_test_acquire(FB_DISCONNECT, "disconnect"))
            return 1;
        s_down = handler;
    } else {
        assert(base == IP_EVENT && id == IP_EVENT_STA_GOT_IP);
        if (fb_test_acquire(FB_IP, "got-ip"))
            return 1;
        s_up = handler;
    }
    return 0;
}

int esp_event_handler_unregister(esp_event_base_t base, int32_t id,
                                 esp_event_handler_t handler) {
    if (base == WIFI_EVENT) {
        assert(s_down == handler && id == WIFI_EVENT_STA_DISCONNECTED);
        return fb_test_release(FB_DISCONNECT, "remove-disconnect");
    }
    assert(base == IP_EVENT && s_up == handler && id == IP_EVENT_STA_GOT_IP);
    return fb_test_release(FB_IP, "remove-ip");
}

int esp_wifi_connect(void) {
    assert(s_level == FB_START);
    if (++s_connects == 1 && test("retry"))
        return 1;
    s_lost = false;
    s_up(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, NULL);
    return 0;
}

int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, void* handle, int cpu) {
    assert(!s_worker && !arg && !handle && !cpu && !strcmp(name, "uros"));
    assert(priority > 0 && stack > 0 && s_level == FB_START);
    if (fb_test_fail("task") || group("shutdown"))
        return 0;
    s_worker = task;
    return pdPASS;
}

void vTaskDelete(void* task) {
    assert(!task && !s_ended);
    s_ended = true;
    longjmp(s_end, 1);
}

void vTaskDelay(unsigned ticks) {
    if (ticks == 1) {
        s_now += test("jitter") || test("resync") ? 2000000 : 20000;
        return;
    }
    assert(ticks == 1000 && s_connects < 5 && s_level == FB_START && !s_active);
    s_now += 1000000;
    if (test("waiting") && s_attempts < 14)
        return;
    if (s_attempts >= ((test("retry") || test("reconnect")) ? 2u : 1u))
        longjmp(s_end, 1);
}

/** \brief           Interrupt the worker at a precise SDK call boundary. */
static void disconnect(void) {
    s_lost = true;
    s_down(NULL, WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, NULL);
    assert(!s_active);
}

void esp_fill_random(void* value, size_t len) {
    uint64_t next = test("random") ? 0 : 100 + s_attempts;
    assert(len == sizeof next);
    memcpy(value, &next, len);
    if (test("admit")) {
        disconnect();
        s_up(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, NULL);
    }
}

void fb_link_session(uint64_t id) {
    assert(!test("waiting"));
    if (id) {
        assert(!s_active && !s_lost && s_synced && id != s_first);
        if (!s_first)
            s_first = id;
        ++s_admits;
    }
    s_active = id;
}

void fb_link_status(const fb_link_t* link) {
    assert(link->at_us == (uint64_t)s_now);
    if (link->state == FB_LINK_CONNECTED) {
        assert(link->network && link->agent && link->session && link->synced);
        assert(s_active && !s_lost);
    }
    if (link->state == FB_LINK_WAIT_AGENT)
        assert(link->network && !link->agent);
    if (link->message_us)
        ++s_messages;
    if (link->state == FB_LINK_DISCONNECTED)
        assert(!s_active);
    ++s_seen[link->state];
    s_link = *link;
}

void fb_link_enable(const fb_request_t* r) {
    assert(s_active && s_active == r->session && !s_lost);
    assert(r->token == 17 && r->seq == 1 && r->received == (uint64_t)s_now);
    assert(r->deadline - r->received == (test("clipped") ? 50000u : 145000u));
    ++s_enables;
}

void fb_link_drive(const fb_request_t* r) {
    assert(s_active && r->session == s_active && !s_lost);
    assert(r->token == 19 && r->seq == 2 && r->velocity.x == 0.125);
    assert(r->deadline - r->received == (test("clipped") ? 50000u : 95000u));
    ++s_drives;
}

void fb_link_stop(void) {
    ++s_stops;
}

bool fb_snapshot(fb_control_snapshot_t* control, fb_readings_t* sensors) {
    assert(s_active && s_synced && !s_lost);
    *control =
        (fb_control_snapshot_t){.sample_us = s_now,
                                .previous = s_now - 10,
                                .odom_valid = true,
                                .commissioned = true,
                                .channel_mask = 15,
                                .counts = {0, 1, 2, 3},
                                .session = test("previous") ? 0 : s_active,
                                .pose = {1, 2, 3}};
    *sensors = (fb_readings_t){.imu_us = s_now - 5, .range_m = 0.25f};
    if (test("snapshot-loss"))
        disconnect();
    if (test("old-fault") || test("fault")) {
        control->state = FB_FAULT;
        control->fault_write_mask = 3;
        control->off_failed = control->timing_failed = true;
        control->off_failures = 5;
        control->timing_faults = 2;
        control->session = test("old-fault") ? 42 : s_active;
        control->idle_token = control->arm_epoch = 14;
        control->request_id = control->last_seq = 73;
    }
    return !test("stale");
}

int rmw_uros_options_set_udp_address(const char* ip, const char* port,
                                     rmw_init_options_t* opts) {
    assert(!strcmp(ip, "192.0.2.1") && !strcmp(port, "8888") && opts);
    return fb_test_fail("address");
}

int rmw_uros_ping_agent_options(int ms, int tries, rmw_init_options_t* opts) {
    assert(tries == 1 && opts);
    if (ms == 150) {
        assert(!s_active && s_link.state == FB_LINK_WAIT_AGENT);
        return test("waiting") || fb_test_fail("discover") ||
               (test("retry") && s_attempts == 1);
    }
    assert(ms == 25 && s_active);
    return fb_test_fail("ping");
}

int rclc_publisher_init_best_effort(rcl_publisher_t* pub, rcl_node_t* node,
                                    const char* type, const char* topic) {
    assert(pub && node && !strcmp(type, "Feedback") &&
           !strcmp(topic, "/fishbot/status"));
    return fb_test_acquire(FB_PUBLISHER, "publisher");
}

int rclc_subscription_init(rcl_subscription_t* sub, rcl_node_t* node,
                           const char* type, const char* topic,
                           const rmw_qos_profile_t* qos) {
    assert(node);
    if (!strcmp(type, "Permit")) {
        assert(!strcmp(topic, "/fishbot/permit") && qos->depth == 2 &&
               qos->reliable);
        *sub = 0;
        return fb_test_acquire(FB_PERMITS, "permits");
    }
    assert(!strcmp(type, "DriveCommand") && !strcmp(topic, "/fishbot/drive"));
    assert(qos->depth == 1 && !qos->reliable);
    *sub = 1;
    return fb_test_acquire(FB_COMMANDS, "commands");
}

int rclc_executor_add_subscription(rclc_executor_t* exec,
                                   rcl_subscription_t* sub, void* msg,
                                   void (*callback)(const void*), int kind) {
    assert(exec && kind == ON_NEW_DATA && msg && callback);
    s_topics[*sub].storage = msg;
    s_topics[*sub].callback = callback;
    return fb_test_fail(*sub ? "on-drive" : "on-permit");
}

int rmw_uros_sync_session(int timeout) {
    assert(timeout == 40);
    ++s_syncs;
    s_synced = !fb_test_fail("sync") && !(test("resync") && s_syncs == 2);
    if (test("slow"))
        s_now += 40001;
    if (test("backwards"))
        --s_now;
    return !s_synced;
}

bool rmw_uros_epoch_synchronized(void) {
    return s_synced;
}

int64_t rmw_uros_epoch_nanos(void) {
    if (test("epoch"))
        return 0;
    return (FB_EPOCH + s_now + (test("jitter") && s_syncs > 1 ? 20001 : 0)) *
           1000;
}

/** \brief           Deliver to the exact storage registered by RCLC. */
static void dispatch(void) {
    uint64_t when = FB_EPOCH + s_now - (test("expired") ? 160000 : 0);
    uint64_t id = test("old-msg") ? s_active - 1 : s_active;
    fishbot_interfaces__msg__Permit* p = s_topics[0].storage;
    fishbot_interfaces__msg__DriveCommand* d = s_topics[1].storage;
    *p = (fishbot_interfaces__msg__Permit){.session_id = id,
                                           .issued_us = when,
                                           .enable = !test("deny"),
                                           .idle_token = 17,
                                           .request_id = 1};
    *d = (fishbot_interfaces__msg__DriveCommand){.session_id = id,
                                                 .issued_us = when,
                                                 .ttl_ms = 100,
                                                 .vx = 0.125f,
                                                 .arm_epoch = 19,
                                                 .seq = 2};
    s_topics[0].callback(p);
    if (!test("deny"))
        s_topics[1].callback(d);
}

int rclc_executor_spin_some(rclc_executor_t* exec, int timeout) {
    static unsigned s_polled;
    assert(exec && timeout == 4000000 && s_active && ++s_spins < 5);
    if (s_polled == s_attempts || test("spin"))
        return 1;
    s_polled = s_attempts;
    if (test("spin-loss") || (test("reconnect") && s_attempts == 1)) {
        disconnect();
        dispatch();
    } else if (test("sync-loss"))
        s_synced = false;
    else if (test("late"))
        s_now += 2500000;
    else if (test("timeout"))
        return RCL_RET_TIMEOUT;
    else {
        if (test("clipped"))
            s_now += 2450000;
        dispatch();
    }
    return RCL_RET_OK;
}

int rcl_publish(rcl_publisher_t* pub, const void* msg, void* alloc) {
    const fishbot_interfaces__msg__Feedback* f = msg;
    assert(pub && !alloc && s_active && s_synced);
    assert(f->session_id == (test("old-fault") ? 0 : s_active));
    if (test("fault") || test("old-fault")) {
        assert(f->fault_write_mask == 3 && f->off_failed && f->timing_failed);
        assert(f->off_failures == 5 && f->timing_faults == 2);
        assert(f->state == FB_FAULT && !f->idle_token && !f->arm_epoch);
        assert(f->request_id == (test("old-fault") ? 0 : 73));
        assert(f->last_seq == f->request_id);
    }
    assert(f->sample_us == (uint64_t)(FB_EPOCH + s_now - 10));
    assert(f->imu_us == f->sample_us + 5 && !f->sonar_us);
    assert(f->counts[3] == 3 && f->pose[2] == 3 && f->odom_valid);
    assert(f->range_m == 0.25f);
    if (fb_test_fail("publish"))
        return 1;
    ++s_sent;
    return 0;
}

void rmw_uros_set_context_entity_destroy_session_timeout(int* context, int ms) {
    assert(context && ms == 0 && !s_active);
}

int rcl_subscription_fini(rcl_subscription_t* sub, rcl_node_t* node) {
    assert(node);
    return *sub ? fb_test_release(FB_COMMANDS, "end-commands")
                : fb_test_release(FB_PERMITS, "end-permits");
}

/** \brief           Verify teardown and visible retry state per failure. */
static void check(void) {
    assert(!s_nvs && !s_active);
    if (!group("live"))
        assert(s_hit);
    if (group("wifi") || group("shutdown")) {
        assert(!s_worker && s_closes == 1 && !s_ended);
        assert(s_link.state == FB_LINK_DISCONNECTED && !s_attempts);
        assert(group("shutdown") ? s_level != 0 : s_level == 0);
        return;
    }
    if (group("cleanup")) {
        assert(s_ended && s_closes == 1 && s_attempts == 1 && !s_level);
        assert(s_link.state == FB_LINK_DISCONNECTED);
        return;
    }
    assert(!s_ended && !s_closes && s_level == FB_START);
    assert(s_seen[FB_LINK_WAIT_NET] && s_seen[FB_LINK_WAIT_AGENT]);
    if (test("waiting")) {
        assert(s_attempts == 14 && !s_admits && !s_spins && !s_sent);
        assert(s_link.state == FB_LINK_WAIT_AGENT && s_now >= 14000000);
        return;
    }
    if (group("setup")) {
        assert(!s_admits && !s_spins && !s_sent && s_attempts == 1);
        if (test("sync"))
            assert(s_link.state == FB_LINK_UNSYNCED);
        else if (!s_syncs && !s_seen[FB_LINK_CONNECTING])
            assert(s_link.state == FB_LINK_WAIT_AGENT);
        else
            assert(s_link.state == FB_LINK_RECONNECTING);
        return;
    }
    if (test("admit") || test("random")) {
        assert(!s_seen[FB_LINK_CONNECTED] && !s_admits && !s_spins);
    } else if (test("spin-loss")) {
        assert(s_link.state == FB_LINK_DISCONNECTED && !s_sent);
        assert(!s_enables && !s_drives);
    } else if (test("snapshot-loss")) {
        assert(s_link.state == FB_LINK_DISCONNECTED && !s_sent);
    } else if (test("sync-loss") || test("late") || test("slow") ||
               test("backwards") || test("epoch")) {
        assert(s_link.state == FB_LINK_UNSYNCED && !s_sent);
    } else if (test("resync") || test("jitter")) {
        assert(s_link.state == FB_LINK_UNSYNCED && s_sent == 1 && s_syncs == 2);
    } else if (test("stale") || test("previous") || test("publish") ||
               test("spin") || test("ping")) {
        assert(!s_sent && s_link.state == FB_LINK_RECONNECTING);
    } else if (test("expired") || test("old-msg") || test("deny")) {
        assert(!s_messages && !s_enables && !s_drives && s_stops == 1);
    } else if (test("timeout")) {
        assert(!s_drives && s_sent == 1);
    } else {
        assert(s_messages && s_drives == 1 && s_enables == 1 && s_sent == 1);
        assert(s_admits == (test("reconnect") ? 2u : 1u));
        if (test("reconnect") || test("retry")) {
            assert(s_attempts == 2 && s_connects == 2 &&
                   s_seen[FB_LINK_RECONNECTING]);
            if (test("reconnect"))
                assert(s_seen[FB_LINK_DISCONNECTED]);
        }
    }
}

int main(int argc, char** argv) {
    assert(argc == 3);
    s_group = argv[1];
    s_case = argv[2];
    fb_ros_start();
    fb_ros_start();
    if (s_worker) {
        if (!setjmp(s_end))
            s_worker(NULL);
    }
    check();
    return 0;
}
