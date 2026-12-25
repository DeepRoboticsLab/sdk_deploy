#pragma once

#include <memory>

namespace rclcpp {
class Node;
class SubscriptionBase;
}

// Keep rclcpp implementation headers out of the control loop and policy.
namespace s10 {
using NodePtr = std::shared_ptr<rclcpp::Node>;
using SubscriptionPtr = std::shared_ptr<rclcpp::SubscriptionBase>;

void Init();
NodePtr MakeNode();
bool Ok();
void Spin(const NodePtr& node);
void SpinSome(const NodePtr& node);
void Shutdown();
}
