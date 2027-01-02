#pragma once

#include <rclcpp/node.hpp>
#include <drdds/msg/battery_data.hpp>
#include <drdds/msg/imu_data.hpp>

namespace s10_ros {
rclcpp::Subscription<drdds::msg::ImuData>::SharedPtr subscribe_imu(
    const rclcpp::Node::SharedPtr& node, const char* topic, const rclcpp::QoS& qos,
    std::function<void(drdds::msg::ImuData::SharedPtr)> callback);
rclcpp::Subscription<drdds::msg::BatteryData>::SharedPtr subscribe_battery(
    const rclcpp::Node::SharedPtr& node, const char* topic, const rclcpp::QoS& qos,
    std::function<void(drdds::msg::BatteryData::SharedPtr)> callback);
}  // namespace s10_ros
