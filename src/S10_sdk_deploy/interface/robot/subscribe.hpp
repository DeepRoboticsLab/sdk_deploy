#pragma once
#include <functional>
#include <memory>
#include <string>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#ifndef S10_HUMBLE_TRANSPORT
#include <rclcpp/rclcpp.hpp>
#endif

namespace rclcpp { class Node; class SubscriptionBase; class PublisherBase; }
namespace transport {
using Node = std::shared_ptr<rclcpp::Node>;
using Subscription = std::shared_ptr<rclcpp::SubscriptionBase>;
#ifndef S10_HUMBLE_TRANSPORT
inline Node open() { return std::make_shared<rclcpp::Node>("rl_deploy"); }
inline void spin(const Node& node) { rclcpp::spin(node); }
inline void spin_some(const Node& node) { rclcpp::spin_some(node); }
template<typename Message, typename Callback>
Subscription subscribe(rclcpp::Node& node, const char* name, size_t depth, Callback callback) {
    return node.create_subscription<Message>(name, depth, std::move(callback));
}
template<typename Message>
class Output {
    std::shared_ptr<rclcpp::Publisher<Message>> publisher_;
public:
    void open(rclcpp::Node& node, const char* name, size_t depth) {
        publisher_ = node.create_publisher<Message>(name, depth);
    }
    void publish(const Message& msg) const { publisher_->publish(msg); }
};
#else
// Only for the SDK's private, default-options node and synchronous callbacks.
// Keep allocation and dispatch paired with the same native message type.
using Publisher = std::shared_ptr<rclcpp::PublisherBase>;
using Allocate = std::shared_ptr<void> (*)();
using Dispatch = std::function<void(std::shared_ptr<void>)>;
Node open();
void spin(const Node&);
void spin_some(const Node&);
Subscription listen(rclcpp::Node&, const char*, size_t,
    const rosidl_message_type_support_t&, Allocate, Dispatch);
Publisher advertise(rclcpp::Node&, const char*, size_t, const rosidl_message_type_support_t&);
void send(const Publisher&, const void*);

template<typename Message, typename Callback>
Subscription subscribe(rclcpp::Node& node, const char* name, size_t depth, Callback callback) {
    return listen(node, name, depth,
        *rosidl_typesupport_cpp::get_message_type_support_handle<Message>(),
        []() -> std::shared_ptr<void> { return std::make_shared<Message>(); },
        [callback](std::shared_ptr<void> msg) {
            callback(std::static_pointer_cast<Message>(msg));
        });
}

template<typename Message>
class Output {
    Publisher publisher_;
public:
    void open(rclcpp::Node& node, const char *name, size_t depth) {
        publisher_ = advertise(node, name, depth,
            *rosidl_typesupport_cpp::get_message_type_support_handle<Message>());
    }
    void publish(const Message& msg) const { send(publisher_, &msg); }
};
#endif
}
