#include "kinova_lowlevel/ForceSubscriber.hpp"

#include <chrono>

namespace kinova_lowlevel {

RclcppGuard::RclcppGuard(int argc, char** argv) {
    rclcpp::init(argc, argv, rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
}

RclcppGuard::~RclcppGuard() {
    rclcpp::shutdown();
}

ForceSubscriber::ForceSubscriber(ForceMailbox& mailbox, const std::string& topic)
    : mailbox_(mailbox),
      node_(std::make_shared<rclcpp::Node>("step1_loop_force")) {
    // Matches the publisher in mae_sensor_node.py: RELIABLE, depth 5.
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();

    sub_ = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
        topic, qos,
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
            onWrench(*msg);
        });

    executor_.add_node(node_);
    // spin_once with a timeout, so the stop flag is seen even if no message
    // ever arrives.
    spin_thread_ = std::thread([this]() {
        while (!stop_.load() && rclcpp::ok()) {
            executor_.spin_once(std::chrono::milliseconds(100));
        }
    });
}

ForceSubscriber::~ForceSubscriber() {
    stop_.store(true);
    if (spin_thread_.joinable()) spin_thread_.join();
}

void ForceSubscriber::onWrench(const geometry_msgs::msg::WrenchStamped& msg) {
    // Stamped on the loop's clock so the loop can compute the sample's age.
    const int64_t t_rx_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    mailbox_.write(msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
                   msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z,
                   t_rx_ns);
}

}  // namespace kinova_lowlevel
