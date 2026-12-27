#pragma once

#include "context.hpp"
#include <functional>
#ifndef S10_SEPARATE_ROS
#include <rclcpp/rclcpp.hpp>
#endif

namespace s10::ros {
using RemoteListener = std::shared_ptr<rclcpp::SubscriptionBase>;

template<typename Message>
RemoteListener ListenForCommand(const Node& node, const char* topic,
    std::function<void(std::shared_ptr<Message>)> handler)
#ifdef S10_SEPARATE_ROS
    ;
#else
{
    return node->create_subscription<Message>(topic, 10, std::move(handler));
}
#endif
}  // namespace s10::ros
