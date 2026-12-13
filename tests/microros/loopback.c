/**
 * \file            loopback.c
 * \brief           Linux time and inert application ports for session.c.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "network.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static unsigned s_generation, s_permit, s_drive, s_stops, s_disconnects;
static uint64_t s_session, s_limit, s_connected, s_disconnected;
static fb_link_state_t s_state;
static bool s_unsynced;

/** \brief           POSIX boot clock replacement, in microseconds. */
int64_t esp_timer_get_time(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

/** \brief           Distinct deterministic session IDs on this test domain. */
void esp_fill_random(void* data, size_t count) {
    assert(count == sizeof s_session);
    uint64_t value = 1000 + s_generation;
    memcpy(data, &value, count);
}

/** \brief           Simulate one scheduler tick without accessing hardware. */
void vTaskDelay(unsigned ticks) {
    struct timespec t = {0, ticks * 1000000};
    nanosleep(&t, NULL);
}

bool fb_network_online(uint32_t generation) {
    uint64_t now = esp_timer_get_time();
    return generation == s_generation && now < s_limit &&
           !(s_connected && now - s_connected > 4300000 && s_permit &&
             s_drive && s_stops);
}

bool fb_network_admit(uint32_t generation, uint64_t session) {
    assert(generation == s_generation && session == 1000u + s_generation);
    s_connected = esp_timer_get_time();
    s_session = session;
    return true;
}

void fb_network_status(uint32_t generation, const fb_link_t* link) {
    assert(generation == s_generation);
    s_state = link->state;
    if (s_state == FB_LINK_UNSYNCED)
        s_unsynced = true;
    if (link->state != FB_LINK_CONNECTED)
        fprintf(stderr, "session state %u\n", (unsigned)link->state);
}

void fb_link_session(uint64_t session) {
    assert(!session && s_session);
    s_disconnected = esp_timer_get_time();
    s_session = 0;
    ++s_disconnects;
}

void fb_link_enable(const fb_request_t* r) {
    assert(r->session == s_session && r->seq == 31 && !r->velocity.x);
    ++s_permit;
}

void fb_link_drive(const fb_request_t* r) {
    assert(r->session == s_session && r->seq == 42 && !r->velocity.x);
    ++s_drive;
}

void fb_link_stop(void) {
    ++s_stops;
}

bool fb_snapshot(fb_control_snapshot_t* c, fb_readings_t* r) {
    *c = (fb_control_snapshot_t){.sample_us = esp_timer_get_time(),
                                 .session = s_session,
                                 .state = FB_IDLE,
                                 .disabled = true,
                                 .cycle = 123,
                                 .pose_cov = {.125f}};
    *r = (fb_readings_t){.imu_status = FB_NO_DEVICE, .range_m = 1.25f};
    return true;
}

/** \brief           Exercise disconnect, reverse cleanup and new admission. */
int main(void) {
    for (s_generation = 1; s_generation <= 2; ++s_generation) {
        s_state = FB_LINK_WAIT_AGENT;
        s_unsynced = false;
        s_connected = s_disconnected = 0;
        s_permit = s_drive = s_stops = 0;
        if (s_generation > 1)
            sleep(1);
        s_limit = esp_timer_get_time() + 12000000;
        assert(fb_session_run("127.0.0.1", s_generation));
        printf("session %u enable=%u zero=%u stop=%u disconnects=%u\n",
               s_generation, s_permit, s_drive, s_stops, s_disconnects);
        printf("admission_us=%llu disconnect_us=%llu\n",
               (unsigned long long)s_connected,
               (unsigned long long)s_disconnected);
        fflush(stdout);
        /* Session cleanup alone does not certify a synchronized window. */
        assert(!s_unsynced && s_state == FB_LINK_RECONNECTING);
        assert(!s_session && s_disconnects == s_generation);
        assert(s_permit && s_drive && s_stops && s_connected &&
               s_disconnected >= s_connected &&
               s_disconnected - s_connected >= 4300000 &&
               (uint64_t)esp_timer_get_time() - s_connected >= 4300000);
    }
    return 0;
}
