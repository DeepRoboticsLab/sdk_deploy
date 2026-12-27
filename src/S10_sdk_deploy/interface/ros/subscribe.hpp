#pragma once

#include "transport.hpp"
#include <functional>
#include <rclcpp/subscription_factory.hpp>
#include <rclcpp/node_interfaces/node_topics_interface.hpp>

namespace s10::ros {
// Use the native Subscription<Message> with the standard allocator,
// message memory strategy and post-construction setup. The SDK uses
// absolute topic names and default options for all inputs.
template<class Message>
std::shared_ptr<Listener<Message>> Subscribe(
    const Node& node, const char* topic, const rclcpp::QoS& qos,
    std::function<void(std::shared_ptr<Message>)> callback) {
    using Subscriber = rclcpp::Subscription<Message>;
    static_assert(std::is_same_v<Listener<Message>, Subscriber>);
    const rclcpp::SubscriptionOptions options;
    auto topics = GetTopics(node);
    auto* base = topics->get_node_base_interface();
    rclcpp::AnySubscriptionCallback<Message, std::allocator<void>> callbacks(*options.get_allocator());
    callbacks.set(std::move(callback));
    auto sub = std::make_shared<Subscriber>(
        base, rclcpp::get_message_type_support_handle<Message>(), topic, qos, std::move(callbacks),
        options, Subscriber::MessageMemoryStrategyType::create_default());
    sub->post_init_setup(base, qos, options);
    topics->add_subscription(sub, options.callback_group);
    return sub;
}
}  // namespace s10::ros
