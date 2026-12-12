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
#include "freertos/FreeRTOS.h"

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static fb_mailbox_t s_pending;
#ifdef FISHBOT_ROS
static fb_link_t s_link = {.state = FB_LINK_WAIT_NET};
#else
static fb_link_t s_link = {.state = FB_LINK_LOCAL};
#endif

void fb_link_session(uint64_t session) {
    portENTER_CRITICAL(&s_lock);
    /* Repeated loss is idempotent. Never discard an unconsumed revoke. */
    bool revoke = session || s_pending.session || s_pending.revoke;
    s_pending = (fb_mailbox_t){.session = session, .revoke = revoke};
    portEXIT_CRITICAL(&s_lock);
}

void fb_link_enable(const fb_request_t* request) {
    portENTER_CRITICAL(&s_lock);
    s_pending.enable = *request;
    s_pending.has_enable = true;
    portEXIT_CRITICAL(&s_lock);
}

void fb_link_drive(const fb_request_t* request) {
    portENTER_CRITICAL(&s_lock);
    if (s_pending.has_drive && (s_pending.drive.session != request->session ||
                                s_pending.drive.token != request->token ||
                                s_pending.drive.seq >= request->seq)) {
        s_pending.revoke = true;
    } else {
        s_pending.drive = *request;
        s_pending.has_drive = true;
    }
    portEXIT_CRITICAL(&s_lock);
}

void fb_link_stop(void) {
    portENTER_CRITICAL(&s_lock);
    s_pending.revoke = true;
    portEXIT_CRITICAL(&s_lock);
}

void fb_mailbox_take(fb_mailbox_t* out) {
    portENTER_CRITICAL(&s_lock);
    *out = s_pending;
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
