#pragma once

#include "context.hpp"
#include <functional>
#include <rclcpp/qos.hpp>
#if __has_include(<rclcpp/version.h>)
#include <rclcpp/version.h>
#endif
#ifdef S10_SEPARATE_ROS
#include <drdds/msg/detail/joints_data_cmd__struct.hpp>
#else
#include <drdds/msg/joints_data_cmd.hpp>
#endif

// The hardware unit stores the native pointers but does not need to parse
// each callback implementation. Limit forward declarations to the two
// supported rclcpp ABIs. Endpoint units check these aliases at compile time.
#if defined(S10_SEPARATE_ROS) && (RCLCPP_VERSION_MAJOR == 16 || RCLCPP_VERSION_MAJOR == 28)
namespace rclcpp {
template<class, class> class Publisher;
template<class, class, class, class, class> class Subscription;
namespace message_memory_strategy {
template<class, class> class MessageMemoryStrategy;
}
}  // namespace rclcpp
namespace s10::ros {
using Allocator = std::allocator<void>;
using Commands = rclcpp::Publisher<drdds::msg::JointsDataCmd, Allocator>;
template<class Message>
using Listener = rclcpp::Subscription<Message, Allocator, Message, Message,
    rclcpp::message_memory_strategy::MessageMemoryStrategy<Message, Allocator>>;
#else
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
namespace s10::ros {
using Commands = rclcpp::Publisher<drdds::msg::JointsDataCmd>;
template<class Message>
using Listener = rclcpp::Subscription<Message>;
#endif

using CommandPtr = std::shared_ptr<Commands>;
template<class Message>
using Callback = std::function<void(std::shared_ptr<Message>)>;

#ifdef S10_SEPARATE_ROS
double Seconds(const builtin_interfaces::msg::Time& stamp);
CommandPtr CommandPublisher(const Node& node);
void Publish(const CommandPtr& pub, const drdds::msg::JointsDataCmd& msg);
template<class Message>
std::shared_ptr<Listener<Message>> Subscribe(
    const Node& node, const char* topic, const rclcpp::QoS& qos, Callback<Message> callback);
#else
inline double Seconds(const builtin_interfaces::msg::Time& stamp) {
    return rclcpp::Time(stamp).seconds();
}
inline CommandPtr CommandPublisher(const Node& node) {
    return node->create_publisher<drdds::msg::JointsDataCmd>("/JOINTS_CMD", 10);
}
inline void Publish(const CommandPtr& pub, const drdds::msg::JointsDataCmd& msg) {
    pub->publish(msg);
}
template<class Message>
std::shared_ptr<Listener<Message>> Subscribe(
    const Node& node, const char* topic, const rclcpp::QoS& qos, Callback<Message> callback) {
    return node->create_subscription<Message>(topic, qos, std::move(callback));
}
#endif
}  // namespace s10::ros
