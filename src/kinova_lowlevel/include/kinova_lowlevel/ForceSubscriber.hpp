#pragma once

/**
 * @file ForceSubscriber.hpp
 * @brief Owns the ROS side of the force path: a node subscribed to
 *        /wrench_raw and the helper thread that spins it.
 *
 * Each message is written into a ForceMailbox together with its host receive
 * time. The 1 kHz loop only ever touches the mailbox, never ROS.
 *
 * Construct this BEFORE the loop thread raises itself to real-time priority:
 * the helper thread copies its creator's scheduling policy and CPU affinity at
 * creation, and must stay at normal priority.
 *
 * RAII: the destructor stops the executor and joins the thread.
 */

#include "kinova_lowlevel/ForceMailbox.hpp"

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <memory>
#include <string>
#include <thread>

namespace kinova_lowlevel {

/// Calls rclcpp::init on construction and rclcpp::shutdown on destruction.
/// ROS signal handlers are not installed, so the caller's SIGINT handler stays
/// in charge of stopping the loop.
class RclcppGuard {
public:
    RclcppGuard(int argc, char** argv);
    ~RclcppGuard();

    RclcppGuard(const RclcppGuard&)            = delete;
    RclcppGuard& operator=(const RclcppGuard&) = delete;
};

class ForceSubscriber {
public:
    /**
     * @param mailbox Destination for every received sample. Must outlive this
     *                object.
     * @param topic   WrenchStamped topic to subscribe to.
     */
    explicit ForceSubscriber(ForceMailbox& mailbox,
                             const std::string& topic = "/wrench_raw");
    ~ForceSubscriber();

    ForceSubscriber(const ForceSubscriber&)            = delete;
    ForceSubscriber& operator=(const ForceSubscriber&) = delete;

private:
    void onWrench(const geometry_msgs::msg::WrenchStamped& msg);

    ForceMailbox& mailbox_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr sub_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::atomic<bool> stop_{false};
    std::thread spin_thread_;
};

}  // namespace kinova_lowlevel
