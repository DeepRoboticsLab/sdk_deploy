#pragma once

#include "transport.hpp"
#include <functional>
#include <rclcpp/subscription.hpp>

#ifdef S10_LEGACY_RCLCPP
#include <rclcpp/node.hpp>
#elif RCLCPP_VERSION_MAJOR == 28
#include <rclcpp/context.hpp>
#include <rclcpp/subscription_options.hpp>
#include <rclcpp/experimental/intra_process_manager.hpp>

// The same functions are used for every message. Their definitions
// are instantiated once in subscription_registration.cpp.
extern template std::shared_ptr<rclcpp::experimental::IntraProcessManager>
    rclcpp::Context::get_sub_context<rclcpp::experimental::IntraProcessManager>();
extern template rcl_subscription_options_t
    rclcpp::SubscriptionOptionsWithAllocator<std::allocator<void>>::to_rcl_subscription_options(
        const rclcpp::QoS&) const;
#endif

namespace s10::ros::detail {
rclcpp::node_interfaces::NodeBaseInterface* Base(const Topics&);
void Register(const Topics&, std::shared_ptr<rclcpp::SubscriptionBase>, const rclcpp::SubscriptionOptions&);
}  // namespace s10::ros::detail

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
#ifdef S10_LEGACY_RCLCPP
    return node->create_subscription<Message>(topic, qos, std::move(callback));
#else
    const rclcpp::SubscriptionOptions options;
    auto topics = GetTopics(node);
    auto* base = detail::Base(topics);
    rclcpp::AnySubscriptionCallback<Message, std::allocator<void>> callbacks(*options.get_allocator());
    callbacks.set(std::move(callback));
    auto sub = std::make_shared<Subscriber>(
        base, rclcpp::get_message_type_support_handle<Message>(), topic, qos, std::move(callbacks),
        options, Subscriber::MessageMemoryStrategyType::create_default());
    sub->post_init_setup(base, qos, options);
    detail::Register(topics, sub, options);
    return sub;
#endif
}
}  // namespace s10::ros
