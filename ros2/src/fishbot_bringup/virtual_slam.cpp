/**
 * \file            virtual_slam.cpp
 * \brief           Finish SLAM callbacks before closing their ROS context.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <slam_toolbox/slam_toolbox_async.hpp>

namespace {
static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<bool> s_stopping{false};

/** \brief           Defer shutdown to the executor thread. */
void stop(int) {
    s_stopping = true;
}

/** \brief           Own the lifetime of the mapper's independent TF input. */
class VirtualMapper final : public slam_toolbox::AsynchronousSlamToolbox {
  public:
    using AsynchronousSlamToolbox::AsynchronousSlamToolbox;

    /** \brief           Join TF callbacks before destroying their targets. */
    void disconnect() {
        tfL_.reset();
        scan_filter_.reset();
        scan_filter_sub_.reset();
    }

    /** \brief           Stop workers before process-wide ROS teardown. */
    void finish() {
        for (auto& thread : threads_)
            thread->join();
        threads_.clear();
    }
};
} /* namespace */

/** \brief           Host the installed Humble asynchronous mapper. */
int main(int argc, char** argv) {
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    rclcpp::init(argc, argv, rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<VirtualMapper>(rclcpp::NodeOptions());
    node->configure();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (!s_stopping && rclcpp::ok())
        executor.spin_once(std::chrono::milliseconds(10));
    executor.remove_node(node);
    node->disconnect();
    /* The mapper joins its workers after rclcpp::ok() becomes false. */
    rclcpp::shutdown();
    node->finish();
    return 0;
}
