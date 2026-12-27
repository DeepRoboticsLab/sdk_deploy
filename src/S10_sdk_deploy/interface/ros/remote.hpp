#pragma once

#include "context.hpp"
#include <functional>

namespace s10::ros {
using RemoteListener = std::shared_ptr<rclcpp::SubscriptionBase>;

template<typename Message>
RemoteListener ListenForCommand(const Node& node, const char* topic,
    std::function<void(std::shared_ptr<Message>)> handler);
}  // namespace s10::ros
