/**
 * \file            virtual_executor.h
 * \brief           Drain each local simulation callback before ROS shutdown.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#ifndef FISHBOT_VIRTUAL_EXECUTOR_H
#define FISHBOT_VIRTUAL_EXECUTOR_H
#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace fishbot {
static_assert(std::atomic<bool>::is_always_lock_free);
inline std::atomic<bool> stopping{false};

/** \brief           Only the executor thread may close the ROS context. */
inline void stop(int) {
    stopping = true;
}

/** \brief           Install both handlers before creating ROS threads. */
inline void init_virtual(int argc, char** argv) {
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    rclcpp::init(argc, argv, rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
}

/** \brief           Finish the current callback and release the executor. */
inline void spin_virtual(const rclcpp::Node::SharedPtr& node) {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (!stopping && rclcpp::ok())
        executor.spin_once(std::chrono::milliseconds(10));
    executor.remove_node(node);
}
} /* namespace fishbot */
#endif
