/**
 * \file            mailbox.c
 * \brief           Synchronize value transfers across the two cores.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "mailbox.h"
#include "app.h"
#ifdef FB_LINUX
#include <pthread.h>
#define portENTER_CRITICAL(lock) pthread_mutex_lock(lock)
#define portEXIT_CRITICAL(lock)  pthread_mutex_unlock(lock)
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
#else
#include "freertos/FreeRTOS.h"

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
#endif
static fb_mailbox_t s_pending;
static uint64_t s_ros_session;
static bool s_mobile;
#ifdef FISHBOT_ROS
static fb_link_t s_link = {.state = FB_LINK_WAIT_NET};
#else
static fb_link_t s_link = {.state = FB_LINK_LOCAL};
#endif

void fb_link_session(uint64_t session) {
    portENTER_CRITICAL(&s_lock);
    s_ros_session = session;
    if (s_mobile) {
        portEXIT_CRITICAL(&s_lock);
        return;
    }
    /* Repeated loss is idempotent. Never discard an unconsumed revoke. */
    bool revoke = session || s_pending.session || s_pending.revoke;
    s_pending = (fb_mailbox_t){.session = session, .revoke = revoke};
    portEXIT_CRITICAL(&s_lock);
}

void fb_link_enable(const fb_request_t* request) {
    portENTER_CRITICAL(&s_lock);
    if (!s_mobile && !s_pending.revoke) {
        s_pending.enable = *request;
        s_pending.arm_pid = (fb_pid_t){0};
        s_pending.arm_duty_pct = 0;
        s_pending.has_enable = true;
    }
    portEXIT_CRITICAL(&s_lock);
}

/** \brief           Only compare frames within the selected producer. */
static void latest(const fb_request_t* request) {
    if (s_pending.has_drive && (s_pending.drive.session != request->session ||
                                s_pending.drive.token != request->token ||
                                s_pending.drive.seq >= request->seq)) {
        s_pending.revoke = true;
    } else {
        s_pending.drive = *request;
        s_pending.has_drive = true;
    }
}

void fb_link_drive(const fb_request_t* request) {
    portENTER_CRITICAL(&s_lock);
    if (!s_mobile && !s_pending.revoke)
        latest(request);
    portEXIT_CRITICAL(&s_lock);
}

bool fb_mobile_submit(const fb_mailbox_t* message) {
    bool accepted = false;
    portENTER_CRITICAL(&s_lock);
    if (message->revoke) {
        s_mobile = false;
        s_pending = (fb_mailbox_t){.session = s_ros_session, .revoke = true};
        accepted = true;
    } else if (!message->has_enable && !message->has_drive) {
        if (message->session && !s_mobile && !s_pending.revoke &&
            !s_pending.has_enable && !s_pending.has_drive) {
            s_mobile = true;
            s_pending =
                (fb_mailbox_t){.session = message->session, .revoke = true};
            accepted = true;
        }
    } else if (s_mobile && !s_pending.revoke &&
               message->session == s_pending.session) {
        if (message->has_enable && !message->has_drive &&
            message->enable.session == message->session &&
            !s_pending.has_enable) {
            s_pending.has_enable = true;
            s_pending.enable = message->enable;
            s_pending.arm_pid = message->arm_pid;
            s_pending.arm_duty_pct = message->arm_duty_pct;
            accepted = true;
        } else if (message->has_drive && !message->has_enable &&
                   message->drive.session == message->session) {
            latest(&message->drive);
            accepted = !s_pending.revoke;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return accepted;
}

void fb_link_stop(void) {
    portENTER_CRITICAL(&s_lock);
    if (!s_mobile)
        s_pending = (fb_mailbox_t){.revoke = true, .session = s_ros_session};
    portEXIT_CRITICAL(&s_lock);
}

void fb_mailbox_take(fb_mailbox_t* out) {
    portENTER_CRITICAL(&s_lock);
    *out = s_pending;
    out->mobile = s_mobile;
    s_pending.arm_pid = (fb_pid_t){0};
    s_pending.arm_duty_pct = 0;
    s_pending.has_drive = false;
    s_pending.has_enable = false;
    s_pending.revoke = false;
    portEXIT_CRITICAL(&s_lock);
}

bool fb_mailbox_cancelled(void* ctx) {
    (void)ctx;
    portENTER_CRITICAL(&s_lock);
    bool stop = s_pending.revoke || s_pending.emergency;
    portEXIT_CRITICAL(&s_lock);
    return stop;
}

void fb_link_status(const fb_link_t* link) {
    portENTER_CRITICAL(&s_lock);
    s_link = *link;
    portEXIT_CRITICAL(&s_lock);
}

void fb_mailbox_read_link(fb_link_t* out) {
    portENTER_CRITICAL(&s_lock);
    *out = s_link;
    portEXIT_CRITICAL(&s_lock);
}
