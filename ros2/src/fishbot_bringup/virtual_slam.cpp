/**
 * \file            virtual_slam.cpp
 * \brief           Finish SLAM callbacks before closing their ROS context.
 * \author          FishBot maintainers
 * \version         3.0.0
 * \date            2026-12-13
 * \copyright       See repository notices for applicable terms.
 */

#include "virtual_executor.h"
#include <slam_toolbox/slam_toolbox_async.hpp>

namespace {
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
    fishbot::init_virtual(argc, argv);
    auto node = std::make_shared<VirtualMapper>(rclcpp::NodeOptions());
    node->configure();
    fishbot::spin_virtual(node);
    node->disconnect();
    /* The mapper joins its workers after rclcpp::ok() becomes false. */
    rclcpp::shutdown();
    node->finish();
    return 0;
}
