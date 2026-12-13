/**
 * \file            control.h
 * \brief           Single-worker command, feedback and output contract.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_CONTROL_H
#define FISHBOT_CONTROL_H
#include "fishbot/motion.h"
#ifdef __cplusplus
extern "C" {
#endif

enum { FB_MAX_TTL_US = 250000, FB_DUTY_TICKS = 500 };
enum { FB_MANUAL_DRIVE_US = 500000 };
enum { FB_MANUAL_STALL_US = 2000000, FB_PROGRESS_WARN_US = 500000 };
typedef enum {
    FB_BOOT,
    FB_IDLE,
    FB_ARMED,
    FB_RUN,
    FB_STOP,
    FB_FAULT
} fb_drive_state_t;
typedef enum {
    FB_OKAY,
    FB_REVOKED,
    FB_DISCONNECTED,
    FB_EXPIRED,
    FB_BAD_COMMAND,
    FB_BAD_CONFIG,
    FB_TIMING,
    FB_BAD_SAMPLE,
    FB_STALLED,
    FB_ESTOP,
    FB_WRITE_FAILED,
    FB_OFF_FAILED,
    FB_STOP_TIMEOUT,
    FB_BAD_MATH
} fb_drive_reason_t;

/** \brief           Fixed point local gains. All zero means omitted. */
typedef struct {
    unsigned kp100, ki100, kd1000;
} fb_pid_t;

/**
 * \brief           Validate a complete set before accepting an ARM request.
 * \param[in]       p: Gains in hundredths (P, I) and thousandths (D).
 * \return          True for explicit, bounded local gains.
 */
static inline bool fb_pid_valid(fb_pid_t p) {
    return p.kp100 >= 50 && p.kp100 <= 400 && p.ki100 <= 1600 && p.kd1000 <= 30;
}

typedef struct {
    fb_geometry_t g;
    fb_limits_t limits;
    int imu_axis; /* signed 1..3 for body up, 0 if not calibrated */
    double gyro_bias_radps;
    int motor_sign[4], encoder_sign[4];
    double kp, ki, max_duty, max_feedback_mps;
    fb_pid_t manual_pid; /* Local default, independent of the host PI. */
    double default_duty; /* no explicit ARM ceiling, zero inherits max_duty */
    unsigned
        channel_mask; /* 1 for the isolated M1 fixture or 15 for the chassis */
    bool commissioned;
    bool local_manual; /* Boot authority for the local mobile producer only. */
    uint32_t manual_min_mv; /* Required bus threshold for local manual mode. */
    /* Optional local speed feedforward. All zero disables it. */
    double ff_offset, ff_blend_mps, ff_quadratic;
    double ff_knee_mps; /* Optional start of the full-speed correction. */
    double deadband;    /* zero unless supported by actuator evidence */
    double min_gain_mps, min_tau_s,
        max_tau_s; /* optional drive response envelope */
} fb_calibration_t;

typedef struct {
    uint64_t session, token, seq, received, deadline;
    fb_planar_t velocity;
    uint32_t source_age_us;
} fb_request_t;
typedef struct {
    uint64_t session; /* 0 when link or clock is unavailable */
    bool revoke, emergency, has_enable, has_drive;
    bool mobile; /* Owner selected by the mailbox, never a wire field. */
    fb_pid_t arm_pid;
    unsigned arm_duty_pct;      /* ARM only, zero keeps the calibrated limit */
    fb_request_t enable, drive; /* token is idle_token or arm_epoch */
} fb_mailbox_t;
typedef struct {
    uint64_t release, start, end;
    uint32_t supply_mv;
    bool supply_ready; /* Fresh and stable. Also verify supply_mv locally. */
    uint32_t count[4]; /* modulo 2^32 */
    unsigned valid;
    bool missed;
    uint64_t imu_us; /* zero if data status or mounting is unknown */
    uint32_t imu_seq;
    double yaw_radps;
} fb_feedback_t;

/** \brief           Last applied output before F008, kept until cold init. */
typedef struct {
    uint32_t driven_us, supply_mv;
    double duty, target_mps;
} fb_stall_t;
typedef struct {
    void* ctx;
    uint64_t (*clock_us)(void*);
    bool (*cancelled)(void*);
    bool (*write)(void*, unsigned wheel, double signed_duty);
    bool (*off)(void*);
} fb_actuator_t;
typedef struct {
    double pose_cov[9], twist_cov[9];
    uint64_t imu_us;
    uint32_t imu_seq;
    bool imu_fused;
} fb_estimate_t;
typedef struct {
    fb_estimate_t estimate;
    fb_calibration_t cfg;
    fb_planner_t planner;
    double target[4], duty_limit; /* active PI ceiling, normalized magnitude */
    fb_drive_state_t state;
    fb_drive_reason_t reason;
    uint64_t session, generation, idle_token, arm_epoch, request_id, last_seq;
    uint64_t checked_us;
    uint64_t last_receipt, armed_since, deadline, previous, prev_release,
        stop_since, idle_since, quiet_since;
    uint32_t counts[4], cycle, worst_us, faults, stall_us[4];
    uint32_t high_us[4]; /* Uninterrupted committed PWM > 50%, no progress. */
    bool baseline, disabled, odom_valid;
    bool off_failed, timing_failed, overrun; /* sticky within one release */
    uint32_t off_failures, timing_faults;
    unsigned fault_write_mask;
    uint64_t quiet_from[4], applied_at[4];
    double stall_distance[4], supported_mps[4];
    int direction[4];
    uint32_t quiet_us[4], reversing_us[4];
    unsigned failed_wheel, write_mask;
    fb_stall_t stall;
    fb_pid_t pid; /* Frozen when permission is granted. */
    double filtered[4], slope[4];
    double measured[4], integral[4], duty[4];
    fb_planar_t pose, twist, cmd;
} fb_controller_t;

/**
 * \brief           Update one planar pose with encoder and optional gyro data.
 * \param[in,out]   c: Worker-owned estimate, geometry and calibration.
 * \param[in]       sample: Borrowed feedback with a monotonic end time.
 * \param[in]       delta: Four direction-corrected counts, logical order.
 * \param[in]       dt_us: Time between accepted samples, in microseconds.
 * \return          False leaves the previous estimate unchanged. A missing
 *                  or uncalibrated gyro falls back to wheel-only motion.
 */
bool fb_estimate_step(fb_controller_t* c, const fb_feedback_t* sample,
                      const int32_t delta[4], uint32_t dt_us);

/**
 * \brief           Bound remaining command lifetime at reception.
 * \param[in,out]   r: Request storage. Failure clears its deadline.
 * \param[in]       issued: Sender epoch time in microseconds.
 * \param[in]       epoch_now: Synchronized receiver time in microseconds.
 * \param[in]       ttl_ms: Sender lifetime, capped at 250 ms.
 * \param[in]       uncertainty_us: Extra age deducted before acceptance.
 * \param[in]       received: Local monotonic receipt time in microseconds.
 * \return          False rejects stale, future or overflowing deadlines.
 */
bool fb_command_window(fb_request_t* r, uint64_t issued, uint64_t epoch_now,
                       uint32_t ttl_ms, uint32_t uncertainty_us,
                       uint64_t received);

/**
 * \brief           Bound local manual DRIVE by the board ticket's lifetime.
 * \param[in,out]   r: Request storage. Failure clears its deadline.
 * \param[in]       issued: Board monotonic ticket time in microseconds.
 * \param[in]       received: Same-clock receipt time in microseconds.
 * \return          True only for an unexpired ticket and a valid deadline.
 */
bool fb_manual_drive_window(fb_request_t* r, uint64_t issued,
                            uint64_t received);

/**
 * \brief           Initialize private worker state or latch a config fault.
 * \param[out]      c: Exclusive controller, retained by the caller.
 * \param[in]       cfg: Static calibration copied during startup.
 */
void fb_control_init(fb_controller_t* c, const fb_calibration_t* cfg);

/**
 * \brief           Retune the PI between steps on the exclusive worker.
 * \param[in,out]   c: Live controller. No remote write access.
 * \param[in]       kp: Proportional duty per m/s.
 * \param[in]       ki: Integral duty per metre.
 * \return          False for local PID, or if matching the current output
 *                  would exceed integrator headroom or a gain is invalid.
 */
bool fb_control_retune(fb_controller_t* c, double kp, double ki);

/**
 * \brief           Recheck the control deadline at the publication boundary.
 * \param[in,out]   c: Exclusive worker state following this release.
 * \param[in]       s: Same immutable feedback as the control step.
 * \param[in]       now: Current monotonic microseconds.
 * \return          False requests immediate off outside all snapshot locks.
 *                  On failure the estimate is invalidated and grants expire.
 */
bool fb_control_checkpoint(fb_controller_t* c, const fb_feedback_t* s,
                           uint64_t now);

/**
 * \brief           Reset drive state and record the shutdown outcome.
 * \param[in,out]   c: Controller after denial, withdrawal or fault.
 * \param[in]       a: Synchronous worker port. No locks may be held.
 */
void fb_control_off(fb_controller_t* c, const fb_actuator_t* a);

/**
 * \brief           Run one release on the control worker, without blocking.
 * \param[in,out]   c: Exclusive persistent controller, never shared.
 * \param[in]       s: Immutable sample, timestamps in monotonic us.
 * \param[in]       m: Borrowed commands for this cycle only.
 * \param[in]       a: Synchronous callbacks with borrowed context.
 * \note            Failures request off and preserve first fault.
 *                  All parameters are required and non-overlapping.
 */
void fb_control_step(fb_controller_t* c, const fb_feedback_t* s,
                     const fb_mailbox_t* m, const fb_actuator_t* a);
#ifdef __cplusplus
}
#endif
#endif
