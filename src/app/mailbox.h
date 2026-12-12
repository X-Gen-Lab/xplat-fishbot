/**
 * \file            mailbox.h
 * \brief           Control consumer and display diagnostics access.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_MAILBOX_H
#define FISHBOT_MAILBOX_H

#include "fishbot/panel.h"

/**
 * \brief           Consume one cycle of pending commands in CPU1 context.
 * \param[out]      out: Caller-owned copy. Session and emergency persist.
 */
void fb_mailbox_take(fb_mailbox_t* out);

/**
 * \brief           Recheck cancellation during the output transaction.
 * \param[in]       ctx: Unused actuator context.
 * \return          True if a stop arrived since mailbox consumption.
 */
bool fb_mailbox_cancelled(void* ctx);

/**
 * \brief           Copy diagnostics without consuming command flags.
 * \param[out]      out: Panel-owned value. LOCAL is the non-ROS default.
 */
void fb_mailbox_read_link(fb_link_t* out);

#endif
