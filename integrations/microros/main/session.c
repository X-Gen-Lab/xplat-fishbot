/**
 * \file            session.c
 * \brief           Single-owner micro-ROS session and time conversion.
 * \author          FishBot maintainers
 * \version         1.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "app.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "network.h"
#include <fishbot_interfaces/msg/drive_command.h>
#include <fishbot_interfaces/msg/feedback.h>
#include <fishbot_interfaces/msg/permit.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <stdlib.h>
#include <string.h>

#define FB_TYPE(T) ROSIDL_GET_MSG_TYPE_SUPPORT(fishbot_interfaces, msg, T)
#define FB_TRY(call)                                                           \
    do {                                                                       \
        if ((call) != RCL_RET_OK)                                              \
            goto close;                                                        \
    } while (0)

enum {
    FB_SYNC_REFRESH_US = 2000000,
    FB_SYNC_TTL_US = 2500000,
    FB_SYNC_BOUND_US = 40000,
    FB_SYNC_DRIFT_US = 20000,
    FB_SYNC_MARGIN_US = 5000
};

/* One worker owns both the executor and all of its callback storage. */
static uint32_t s_generation;
static uint64_t s_id, s_sync_at;
static int64_t s_offset;
static uint32_t s_uncertainty;
static fishbot_interfaces__msg__Permit s_permit;
static fishbot_interfaces__msg__DriveCommand s_drive;
static fishbot_interfaces__msg__Feedback s_msg;
static fb_link_t s_link;

/** \brief           Publish diagnostics only for the current network. */
static void status(fb_link_state_t state) {
    s_link.state = state;
    s_link.at_us = esp_timer_get_time();
    fb_network_status(s_generation, &s_link);
}

/** \brief           Bound both synchronization latency and offset changes. */
static bool synchronize(void) {
    int64_t before = esp_timer_get_time();
    if (rmw_uros_sync_session(40) != RMW_RET_OK ||
        !rmw_uros_epoch_synchronized())
        return false;
    int64_t epoch = rmw_uros_epoch_nanos() / 1000;
    int64_t after = esp_timer_get_time();
    if (before < 0 || after <= 0 || after < before || epoch < after ||
        after - before > FB_SYNC_BOUND_US)
        return false;
    int64_t next = epoch - after;
    if (s_sync_at && llabs(next - s_offset) > FB_SYNC_DRIFT_US)
        return false;
    s_uncertainty = (uint32_t)(after - before) + FB_SYNC_MARGIN_US;
    s_offset = next;
    s_sync_at = after;
    return true;
}

/** \brief           Never trust an expired, lost or regressed clock. */
static bool fresh(uint64_t now) {
    return s_sync_at && now >= s_sync_at && now - s_sync_at < FB_SYNC_TTL_US &&
           rmw_uros_epoch_synchronized();
}

/** \brief           Convert source age to a bounded local deadline. */
static bool receive(fb_request_t* r, uint64_t issued, uint32_t ttl) {
    uint64_t now = esp_timer_get_time();
    if (r->session != s_id || !fresh(now) || !fb_network_online(s_generation) ||
        !fb_command_window(r, issued, now + s_offset, ttl, s_uncertainty, now))
        return false;
    if (r->deadline > s_sync_at + FB_SYNC_TTL_US)
        r->deadline = s_sync_at + FB_SYNC_TTL_US;
    s_link.message_us = now;
    return true;
}

/** \brief           Accept withdrawal even when the source clock is lost. */
static void on_permit(const void* data) {
    const fishbot_interfaces__msg__Permit* p = data;
    fb_request_t r = {.session = p->session_id,
                      .token = p->idle_token,
                      .seq = p->request_id,
                      .velocity = {p->vx, p->vy, p->wz}};
    if (!p->enable)
        fb_link_stop();
    else if (receive(&r, p->issued_us, 150))
        fb_link_enable(&r);
}

/** \brief           Revoke on an invalid drive request. */
static void on_drive(const void* data) {
    const fishbot_interfaces__msg__DriveCommand* p = data;
    fb_request_t r = {.session = p->session_id,
                      .token = p->arm_epoch,
                      .seq = p->seq,
                      .velocity = {p->vx, p->vy, p->wz}};
    if (receive(&r, p->issued_us, p->ttl_ms))
        fb_link_drive(&r);
    else
        fb_link_stop();
}

/** \brief           Do not relabel an older session's data after reconnect. */
static bool publish(rcl_publisher_t* pub) {
    fb_control_snapshot_t c;
    fb_readings_t r;
    if (!fb_snapshot(&c, &r))
        return true;
    if (c.session != s_id) {
        /* A latched fault may predate admission and never adopt the ID. */
        if (c.state != FB_FAULT)
            return true;
        c.session = c.request_id = c.last_seq = 0;
    }
    if (c.state == FB_FAULT)
        c.idle_token = c.arm_epoch = 0;
    s_msg.session_id = c.session;
    s_msg.idle_token = c.idle_token;
    s_msg.arm_epoch = c.arm_epoch;
    s_msg.request_id = c.request_id;
    s_msg.last_seq = c.last_seq;
    s_msg.sample_us = (c.odom_valid ? c.previous : c.sample_us) + s_offset;
    s_msg.write_mask = c.write_mask;
    s_msg.fault_write_mask = c.fault_write_mask;
    s_msg.off_failed = c.off_failed;
    s_msg.off_failures = c.off_failures;
    s_msg.timing_failed = c.timing_failed;
    s_msg.timing_faults = c.timing_faults;
    s_msg.failed_wheel = c.failed_wheel;
    memcpy(s_msg.counts, c.counts, sizeof c.counts);
    s_msg.cycle = c.cycle;
    s_msg.worst_us = c.worst_us;
    s_msg.faults = c.faults;
    s_msg.reason = c.reason;
    s_msg.state = c.state;
    s_msg.disabled = c.disabled;
    s_msg.commissioned = c.commissioned;
    s_msg.odom_valid = c.odom_valid && c.commissioned && c.channel_mask == 15;
    s_msg.imu_fused = s_msg.odom_valid && c.imu_fused;
    memcpy(s_msg.pose_cov, c.pose_cov, sizeof c.pose_cov);
    memcpy(s_msg.twist_cov, c.twist_cov, sizeof c.twist_cov);
    s_msg.pose[0] = c.pose.x;
    s_msg.pose[1] = c.pose.y;
    s_msg.pose[2] = c.pose.yaw;
    s_msg.twist[0] = c.twist.x;
    s_msg.twist[1] = c.twist.y;
    s_msg.twist[2] = c.twist.yaw;
    for (int i = 0; i < 4; ++i)
        s_msg.wheel[i] = c.measured[i];
    s_msg.imu_us = r.imu_us ? r.imu_us + s_offset : 0;
    s_msg.sonar_us = r.sonar_us ? r.sonar_us + s_offset : 0;
    s_msg.imu_seq = r.imu_seq;
    s_msg.sonar_seq = r.sonar_seq;
    s_msg.imu_status = r.imu_status;
    s_msg.sonar_status = r.sonar_status;
    s_msg.led_failed = r.led_failed;
    s_msg.range_m = r.range_m;
    memcpy(s_msg.acceleration, r.accel, sizeof r.accel);
    memcpy(s_msg.angular, r.gyro, sizeof r.gyro);
    if (!fb_network_online(s_generation) ||
        rcl_publish(pub, &s_msg, NULL) != RCL_RET_OK)
        return false;
    s_link.published_us = esp_timer_get_time();
    return true;
}

bool fb_session_run(const char* agent, uint32_t generation) {
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
    rclc_support_t support = {0};
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t permits = rcl_get_zero_initialized_subscription();
    rcl_subscription_t commands = rcl_get_zero_initialized_subscription();
    rcl_publisher_t feedback_pub = rcl_get_zero_initialized_publisher();
    rclc_executor_t exec = rclc_executor_get_zero_initialized_executor();
    unsigned level = 0;
    bool clean = true;
    bool admitted = false;
    s_generation = generation;
    s_id = 0;
    s_sync_at = 0;
    s_link = (fb_link_t){.network = true};
    status(FB_LINK_WAIT_AGENT);
    FB_TRY(rcl_init_options_init(&opts, allocator));
    level = 1;
    rmw_init_options_t* rmw = rcl_init_options_get_rmw_init_options(&opts);
    if (!rmw ||
        rmw_uros_options_set_udp_address(agent, "8888", rmw) != RMW_RET_OK ||
        rmw_uros_ping_agent_options(150, 1, rmw) != RMW_RET_OK ||
        !fb_network_online(generation))
        goto close;
    s_link.agent = true;
    status(FB_LINK_CONNECTING);
    FB_TRY(
        rclc_support_init_with_options(&support, 0, NULL, &opts, &allocator));
    level = 2;
    FB_TRY(rclc_node_init_default(&node, "fishbot_mcu", "", &support));
    level = 3;
    FB_TRY(rclc_publisher_init_best_effort(
        &feedback_pub, &node, FB_TYPE(Feedback), "/fishbot/status"));
    level = 4;
    rmw_qos_profile_t permit_qos = rmw_qos_profile_default;
    permit_qos.depth = 2;
    FB_TRY(rclc_subscription_init(&permits, &node, FB_TYPE(Permit),
                                  "/fishbot/permit", &permit_qos));
    level = 5;
    rmw_qos_profile_t drive_qos = rmw_qos_profile_sensor_data;
    drive_qos.depth = 1;
    FB_TRY(rclc_subscription_init(&commands, &node, FB_TYPE(DriveCommand),
                                  "/fishbot/drive", &drive_qos));
    level = 6;
    FB_TRY(rclc_executor_init(&exec, &support.context, 2, &allocator));
    level = 7;
    FB_TRY(rclc_executor_add_subscription(&exec, &permits, &s_permit, on_permit,
                                          ON_NEW_DATA));
    FB_TRY(rclc_executor_add_subscription(&exec, &commands, &s_drive, on_drive,
                                          ON_NEW_DATA));
    s_link.session = true;
    if (!synchronize()) {
        s_link.state = FB_LINK_UNSYNCED;
        goto close;
    }
    esp_fill_random(&s_id, sizeof s_id);
    if (!fresh(esp_timer_get_time())) {
        s_link.state = FB_LINK_UNSYNCED;
        goto close;
    }
    if (!fb_network_admit(generation, s_id))
        goto close;
    admitted = true;
    s_link.synced = true;
    status(FB_LINK_CONNECTED);
    uint64_t send = 0, ping = 0;
    while (fb_network_online(generation)) {
        uint64_t now = esp_timer_get_time();
        if (!fresh(now) ||
            (now - s_sync_at >= FB_SYNC_REFRESH_US && !synchronize())) {
            s_link.state = FB_LINK_UNSYNCED;
            break;
        }
        if (now >= ping) {
            if (rmw_uros_ping_agent_options(25, 1, rmw) != RMW_RET_OK)
                break;
            ping = now + 200000;
        }
        if (!fb_network_online(generation))
            break;
        rcl_ret_t result = rclc_executor_spin_some(&exec, RCL_MS_TO_NS(4));
        if (result != RCL_RET_OK && result != RCL_RET_TIMEOUT)
            break;
        if (!fb_network_online(generation))
            break;
        now = esp_timer_get_time();
        if (!fresh(now)) {
            s_link.state = FB_LINK_UNSYNCED;
            break;
        }
        if (now >= send) {
            if (!publish(&feedback_pub))
                break;
            status(FB_LINK_CONNECTED);
            send = now + 20000;
        }
        /* A millisecond can round down to zero at a slower tick rate. */
        vTaskDelay(1);
    }
close:
    /* Repeated discovery timeouts must not interrupt an idle controller. */
    if (admitted)
        fb_link_session(0);
    s_id = 0;
    fb_link_state_t next = FB_LINK_RECONNECTING;
    if (s_link.state == FB_LINK_UNSYNCED)
        next = FB_LINK_UNSYNCED;
    else if (!s_link.agent)
        next = FB_LINK_WAIT_AGENT;
    s_link = (fb_link_t){.network = true};
    status(next);
    if (level >= 2) {
        rmw_uros_set_context_entity_destroy_session_timeout(
            rcl_context_get_rmw_context(&support.context), 0);
    }
    if (level >= 7 && rclc_executor_fini(&exec) != RCL_RET_OK)
        clean = false;
    if (level >= 6 && rcl_subscription_fini(&commands, &node) != RCL_RET_OK)
        clean = false;
    if (level >= 5 && rcl_subscription_fini(&permits, &node) != RCL_RET_OK)
        clean = false;
    if (level >= 4 && rcl_publisher_fini(&feedback_pub, &node) != RCL_RET_OK)
        clean = false;
    if (level >= 3 && rcl_node_fini(&node) != RCL_RET_OK)
        clean = false;
    if (level >= 2 && rclc_support_fini(&support) != RCL_RET_OK)
        clean = false;
    if (level >= 1 && rcl_init_options_fini(&opts) != RCL_RET_OK)
        clean = false;
    return clean;
}
