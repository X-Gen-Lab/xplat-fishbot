/**
 * \file            simulator.cpp
 * \brief           Local DDS adapter for the production C controller and plant.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "plant.h"
#include "virtual_executor.h"
#include "virtual_time.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fishbot_interfaces/msg/drive_command.hpp>
#include <fishbot_interfaces/msg/feedback.hpp>
#include <fishbot_interfaces/msg/permit.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace {
using Drive = fishbot_interfaces::msg::DriveCommand;
using Permit = fishbot_interfaces::msg::Permit;
using Feedback = fishbot_interfaces::msg::Feedback;
using Joint = sensor_msgs::msg::JointState;
using Scan = sensor_msgs::msg::LaserScan;
using Clock = rosgraph_msgs::msg::Clock;

/** \brief           Range along a ray to one wall of a rectangular room. */
double wall(double position, double direction, double extent) {
    if (std::abs(direction) < 1.e-12)
        return INFINITY;
    return (std::copysign(extent, direction) - position) / direction;
}

/** \brief           Single-threaded owner of a private virtual chassis. */
class Simulator : public rclcpp::Node {
    fb_plant_t plant_{};
    fb_mailbox_t input_{};
    rclcpp::Subscription<Drive>::SharedPtr drives_;
    rclcpp::Subscription<Permit>::SharedPtr permits_;
    rclcpp::Publisher<Clock>::SharedPtr clock_;
    rclcpp::Publisher<Feedback>::SharedPtr status_;
    rclcpp::Publisher<Joint>::SharedPtr joints_;
    rclcpp::Publisher<Scan>::SharedPtr scans_;
    rclcpp::TimerBase::SharedPtr timer_;
    fishbot::VirtualTime time_;
    uint64_t permit_until_{}, drive_until_{}, active_until_{};
    double radius_;
    bool wait_for_bridge_;

    /** \brief           Share CLOCK_MONOTONIC with the local bridge. */
    static uint64_t stamp_us() {
        using namespace std::chrono;
        const auto t = steady_clock::now().time_since_epoch();
        return duration_cast<microseconds>(t).count();
    }

    /** \brief           Bind each request to both time domains. */
    bool receive(fb_request_t& r, uint64_t issued, uint32_t ttl,
                 uint64_t& expires) {
        return r.session == input_.session &&
               time_.window(r, issued, stamp_us(), ttl, expires);
    }

    /** \brief           Import a zero-velocity authorization or withdrawal. */
    void permit(const Permit& m) {
        auto& r = input_.enable;
        r.session = m.session_id;
        r.token = m.idle_token;
        r.seq = m.request_id;
        r.velocity = {m.vx, m.vy, m.wz};
        if (!m.enable || !receive(r, m.issued_us, 150, permit_until_) ||
            input_.has_enable)
            input_.revoke = true;
        else
            input_.has_enable = true;
    }

    /** \brief           Reject a stale or conflicting motion frame. */
    void drive(const Drive& m) {
        auto& r = input_.drive;
        if (input_.has_drive && (m.seq <= r.seq || m.arm_epoch != r.token))
            input_.revoke = true;
        r.session = m.session_id;
        r.token = m.arm_epoch;
        r.seq = m.seq;
        r.velocity = {m.vx, m.vy, m.wz};
        if (!receive(r, m.issued_us, m.ttl_ms, drive_until_))
            input_.revoke = true;
        else
            input_.has_drive = true;
    }

    /** \brief           Scan the 6 m square room centered at (-1, 0) m. */
    void scan(const rclcpp::Time& when) {
        const auto& pose = plant_.truth;
        Scan s;
        s.header.frame_id = "laser";
        s.header.stamp = when;
        s.range_min = .0625;
        s.range_max = 12.;
        s.angle_min = -3.14159265;
        s.angle_increment = -s.angle_min / 180;
        s.angle_max = s.angle_min + 359 * s.angle_increment;
        s.scan_time = .1;
        for (int i = 0; i < 360; i++) {
            double a = pose.yaw + s.angle_min + i * s.angle_increment;
            double x = wall(pose.x + 1., std::cos(a), 3.);
            double y = wall(pose.y, std::sin(a), 3.);
            double range = std::min(x, y);
            s.ranges.push_back(range >= s.range_min && range <= s.range_max
                                   ? range
                                   : INFINITY);
        }
        scans_->publish(s);
    }

    /** \brief           Advance one model step and send 50 Hz DDS data. */
    void step() {
        /* Only the first step depends on graph assembly. Once started,
         * a lost writer must never suspend the plant or its watchdogs. */
        if (wait_for_bridge_) {
            if (!permits_->get_publisher_count() ||
                !drives_->get_publisher_count())
                return;
            wait_for_bridge_ = false;
        }
        const uint64_t now = stamp_us();
        if ((active_until_ && now >= active_until_) ||
            (input_.has_enable && now >= permit_until_) ||
            (input_.has_drive && now >= drive_until_))
            input_.revoke = true;
        auto previous = plant_.control.state;
        fb_plant_step(&plant_, &input_);
        const auto& c = plant_.control;
        if (c.state == FB_ARMED && previous != FB_ARMED)
            active_until_ = now + FB_MAX_TTL_US;
        else if (c.state == FB_RUN && input_.has_drive)
            active_until_ = drive_until_;
        else if (c.state != FB_ARMED && c.state != FB_RUN)
            active_until_ = 0;
        uint64_t session = input_.session;
        input_ = {};
        input_.session = session;
        const uint64_t sample = stamp_us();
        time_.sample(sample, plant_.sample_us);
        const rclcpp::Time when(sample * 1000);
        Clock tick;
        tick.clock = when;
        clock_->publish(tick);
        if (c.cycle % 2)
            return;
        Feedback f;
        f.session_id = c.session;
        f.idle_token = c.idle_token;
        f.arm_epoch = c.arm_epoch;
        f.request_id = c.request_id;
        f.last_seq = c.last_seq;
        f.sample_us = sample;
        f.cycle = c.cycle;
        f.disabled = c.disabled;
        f.commissioned = c.cfg.commissioned;
        f.state = c.state;
        f.reason = c.reason;
        f.worst_us = c.worst_us;
        f.faults = c.faults;
        f.failed_wheel = c.failed_wheel;
        f.write_mask = c.write_mask;
        f.fault_write_mask = c.fault_write_mask;
        f.off_failed = c.off_failed;
        f.off_failures = c.off_failures;
        f.timing_failed = c.timing_failed;
        f.timing_faults = c.timing_faults;
        f.odom_valid = c.odom_valid;
        f.pose = {c.pose.x, c.pose.y, c.pose.yaw};
        f.twist = {float(c.twist.x), float(c.twist.y), float(c.twist.yaw)};
        f.imu_fused = c.estimate.imu_fused;
        const auto& r = plant_.readings;
        auto epoch = [&](uint64_t t) {
            return t && t <= plant_.sample_us
                       ? f.sample_us - (plant_.sample_us - t)
                       : 0;
        };
        f.imu_us = epoch(r.imu_us);
        f.sonar_us = epoch(r.sonar_us);
        f.imu_seq = r.imu_seq;
        f.sonar_seq = r.sonar_seq;
        f.imu_status = r.imu_status;
        f.sonar_status = r.sonar_status;
        for (size_t i = 0; i < 3; i++) {
            f.angular[i] = r.gyro[i];
            f.acceleration[i] = r.accel[i];
        }
        f.range_m = r.range_m;
        for (size_t i = 0; i < 9; i++) {
            f.pose_cov[i] = c.estimate.pose_cov[i];
            f.twist_cov[i] = c.estimate.twist_cov[i];
        }
        Joint j;
        j.header.stamp = when;
        j.name = {"hub_fl", "hub_fr", "hub_rl", "hub_rr"};
        for (size_t i = 0; i < 4; i++) {
            f.wheel[i] = c.measured[i];
            f.counts[i] = c.counts[i];
            j.position.push_back(plant_.distance[i] / radius_);
            j.velocity.push_back(plant_.speed[i] / radius_);
        }
        status_->publish(f);
        joints_->publish(j);
        if (c.cycle % 10 == 0)
            scan(when);
    }

  public:
    /** \brief           Bind only the simulator protocol topics. */
    Simulator() : Node("fishbot_simulator") {
        fb_plant_init(&plant_, declare_parameter("mecanum", false), 42);
        radius_ = FB_SIM_RADIUS_M;
        input_.session = now().nanoseconds(); /* Identity only. */
        clock_ = create_publisher<Clock>("/clock", 1);
        auto latest = rclcpp::QoS(1).best_effort();
        /* The monitor requests reliable data. Control stays best effort. */
        status_ = create_publisher<Feedback>("/sim/fishbot/status", 1);
        scans_ = create_publisher<Scan>("/scan", 1);
        joints_ = create_publisher<Joint>("/joint_states", 1);
        permits_ = create_subscription<Permit>(
            "/sim/fishbot/permit", 2, [this](const Permit& m) { permit(m); });
        drives_ = create_subscription<Drive>(
            "/sim/fishbot/drive", latest, [this](const Drive& m) { drive(m); });
        wait_for_bridge_ = declare_parameter("wait_for_bridge", false);
        timer_ = create_wall_timer(std::chrono::microseconds(FB_PERIOD_US),
                                   [this] { step(); });
    }
};
} /* namespace */

/** \brief           Refuse the default domain and non-local transports. */
int main(int argc, char** argv) {
    const char* local = std::getenv("ROS_LOCALHOST_ONLY");
    const char* domain = std::getenv("ROS_DOMAIN_ID");
    if (!local || std::string(local) != "1" || !domain ||
        std::atoi(domain) <= 0 || std::atoi(domain) > 101)
        return 2;
    fishbot::init_virtual(argc, argv);
    fishbot::spin_virtual(std::make_shared<Simulator>());
    rclcpp::shutdown();
    return 0;
}
