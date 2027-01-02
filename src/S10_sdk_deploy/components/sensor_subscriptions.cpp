#include "sensor_subscriptions.h"

namespace s10_ros {
rclcpp::Subscription<drdds::msg::ImuData>::SharedPtr subscribe_imu(
    const rclcpp::Node::SharedPtr& node, const char* topic, const rclcpp::QoS& qos,
    std::function<void(drdds::msg::ImuData::SharedPtr)> callback) {
    return node->create_subscription<drdds::msg::ImuData>(topic, qos, std::move(callback));
}
rclcpp::Subscription<drdds::msg::BatteryData>::SharedPtr subscribe_battery(
    const rclcpp::Node::SharedPtr& node, const char* topic, const rclcpp::QoS& qos,
    std::function<void(drdds::msg::BatteryData::SharedPtr)> callback) {
    return node->create_subscription<drdds::msg::BatteryData>(topic, qos, std::move(callback));
}
}  // namespace s10_ros
