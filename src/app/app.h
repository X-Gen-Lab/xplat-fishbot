/**
 * \file            app.h
 * \brief           Application boundary for communication and startup.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_APP_H
#define FISHBOT_APP_H

#include "fishbot/panel.h"

/**
 * \brief           Value snapshot of one completed control cycle.
 * \details         Timestamps use monotonic microseconds. previous marks the
 *                  last valid count read. sample_us marks cycle completion.
 *                  Counts are raw modulo 2^32, measured speeds are m/s.
 *                  Bits and arrays use logical order after signoff, socket
 *                  order otherwise. failed_wheel is one-based or zero.
 */
typedef struct {
    uint64_t sample_us, previous, deadline;
    uint64_t session, idle_token, arm_epoch, request_id, last_seq;
    uint32_t cycle, worst_us, missed, faults, counts[4];
    unsigned channel_mask, failed_wheel, write_mask, valid;
    unsigned fault_write_mask;
    uint32_t off_failures, timing_faults;
    bool off_failed, timing_failed;
    bool commissioned, local_manual, disabled, odom_valid;
    bool supply_ready;
    uint32_t supply_mv;
    fb_stall_t stall;
    fb_pid_t pid;
    unsigned no_progress;
    uint32_t high_us;
    fb_drive_state_t state;
    fb_drive_reason_t reason;
    fb_planar_t pose, twist;
    double measured[4], target[4], duty[4], duty_limit;
    bool stationary;
    float pose_cov[9], twist_cov[9];
    bool imu_fused;
} fb_control_snapshot_t;

/**
 * \brief           Enter once from the serialized cold startup task.
 * \note            Reentry is rejected even after an aborted initialization.
 *                  Successful startup retains the task for slow diagnostics.
 */
void fb_app_run(void);

/**
 * \brief           Replace all pending requests and revoke old permission.
 * \param[in]       session: New connection ID, or zero on loss of trust.
 * \note            Communication task context. Copies values without waiting.
 */
void fb_link_session(uint64_t session);

/**
 * \brief           Copy an enable request into the control mailbox.
 * \param[in]       request: Non-null, borrowed only during this call.
 */
void fb_link_enable(const fb_request_t* request);

/**
 * \brief           Copy a drive request or revoke on a conflicting update.
 * \param[in]       request: Non-null, borrowed only during this call.
 */
void fb_link_drive(const fb_request_t* request);

/** \brief           Request withdrawal, including during a pending commit. */
void fb_link_stop(void);

/**
 * \brief           Publish link diagnostics without changing permission.
 * \param[in]       link: Non-null, copied by value from the communication task.
 */
void fb_link_status(const fb_link_t* link);

/**
 * \brief           Read independently sampled control and sensor values.
 * \param[out]      control: Required private copy of the last control cycle.
 * \param[out]      sensors: Required copy including per-sensor age status.
 * \return          False for an absent or stale cycle. Discard both outputs.
 * \note            Task context only. No wait for a new value or I/O.
 */
bool fb_snapshot(fb_control_snapshot_t* control, fb_readings_t* sensors);

/**
 * \brief           Serialize a lease transition, withdrawal or value transfer.
 * \param[in]       message: Borrowed single operation. A bare nonzero session
 *                  reserves the mailbox after a disabled idle snapshot.
 * \return          True means accepted for processing, never confirmation.
 */
bool fb_mobile_submit(const fb_mailbox_t* message);

#ifdef FISHBOT_MOBILE
/** \brief           Initialize network settings before control release. */
void fb_mobile_start(void);

/**
 * \brief           Check provisioned AP authority before the first cycle.
 * \return          True for the board-bound standalone manual service.
 */
bool fb_mobile_manual(void);

/**
 * \brief           Copy network identity without waiting in sensing context.
 * \param[in,out]   out: Required panel copy, modified only during the call.
 */
void fb_mobile_panel(fb_panel_input_t* out);
#endif

#ifdef FISHBOT_ROS
/** \brief           Complete network settings access before periodic control.
 */
void fb_ros_start(void);
#endif

#endif
