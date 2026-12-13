/**
 * \file            external.h
 * \brief           Local, single event-loop port to the Humble gateway.
 * \author          FishBot maintainers
 */
#ifndef FISHBOT_EXTERNAL_H
#define FISHBOT_EXTERNAL_H

#include "app.h"
#include "fb_feedback_fields.h"
#include <stddef.h>

/**
 * \brief           Reset the local sample when binding a new gateway.
 * \param[in]       observe: Disallow every command, including withdrawals.
 */
void fb_external_open(bool observe);

/** \brief           Mark UTC feedback unavailable on a clock discontinuity. */
void fb_external_invalidate(void);

/**
 * \brief           Read the last unexpired feedback.
 * \param[out]      control: Owned copy on success, unchanged on failure.
 * \param[out]      sensors: Owned copy in SI units, same sample as control.
 * \return          False outside the monotonic 150 ms window.
 */
bool fb_external_snapshot(fb_control_snapshot_t* control,
                          fb_readings_t* sensors);

/**
 * \brief           Post one command from the service, with revoke priority.
 * \param[in]       mail: Borrowed request. Timestamps are monotonic us.
 * \return          True only for a queued command or an empty transaction.
 */
bool fb_external_submit(const fb_mailbox_t* mail);

/**
 * \brief           Begin one goal transaction, or cancel and withdraw.
 * \param[in]       cancel: Ignore pose when true.
 * \param[in]       x: Map coordinate, m.
 * \param[in]       y: Map coordinate, m.
 * \param[in]       yaw: Counterclockwise heading, rad.
 * \param[in]       issued: Original navigation ticket in monotonic us.
 * \return          False when not ready. Acceptance does not imply execution.
 */
bool fb_external_navigate(bool cancel, double x, double y, double yaw,
                          uint64_t issued);

/** \brief           Keep the lease barrier until both stop and result. */
bool fb_external_navigating(void);

/**
 * \brief           Copy one newer monotonic sample into local storage.
 * \param[in]       sample: Borrowed generated Feedback structure.
 * \param[in]       size: Byte count of the caller's ABI structure.
 * \return          False discards stale, reordered or incompatible samples.
 */
bool fb_external_feedback(const fb_ros_feedback_t* sample, size_t size);

/**
 * \brief           Transfer one command to rclpy over the local ABI.
 * \param[out]      ids: Four words, session, token, sequence and issue us.
 * \param[out]      values: Three SI values, velocity or pose.
 * \return          0 for none, 1 stop, 2 permit, 3 drive, 4 navigate.
 */
int fb_external_take(uint64_t ids[4], double values[3]);

/**
 * \brief           Record graph health and completed action cleanup.
 * \param[in]       ready: Gateway can accept a new goal.
 * \param[in]       done: Terminal action and later disabled feedback seen.
 */
void fb_external_graph(bool ready, bool done);

#endif
