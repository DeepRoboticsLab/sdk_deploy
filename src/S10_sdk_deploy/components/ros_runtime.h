#pragma once

#include <memory>

namespace rclcpp { class Node; }

// Keep ROS template headers out of the state machine and policy.
namespace s10_ros {
void init();
void shutdown();
bool ok();
std::shared_ptr<rclcpp::Node> make_node();
void spin(const std::shared_ptr<rclcpp::Node>& node);
}  // namespace s10_ros
