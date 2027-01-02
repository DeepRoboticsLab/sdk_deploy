#pragma once
#include "ros_runtime.h"
#include <utility>

#ifdef S10_COMPACT_ROS
#include <rclcpp/time.hpp>
#include <rclcpp/qos.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <stdexcept>
// The default SDK has exactly one published message type. Keep the
// publisher's allocator conversion private to transport.cpp.
namespace drdds { namespace msg { template<class Allocator> struct JointsDataCmd_; } }
#else
#include <rclcpp/node.hpp>
#endif

namespace s10_ros {
void spin_some(const std::shared_ptr<rclcpp::Node>& node);

#ifdef S10_COMPACT_ROS
// Keep node and executor headers private to transport.cpp. Only the message
// factories and callback adapters need generated message definitions.
// These six concrete ROSIDL messages have no rclcpp type adapters. The
// generated C++ support library exports the same specializations used by
// rclcpp. Avoid instantiating unused builders, YAML traits and adapters.
template<class Msg>
const rosidl_message_type_support_t& message_support() {
    const auto* support = rosidl_typesupport_cpp::get_message_type_support_handle<Msg>();
    if (!support) throw std::runtime_error("Type support handle unexpectedly nullptr");
    return *support;
}

class TypedInput;
class Output;
using Any = std::shared_ptr<void>;

std::shared_ptr<TypedInput> bind_input(const std::shared_ptr<rclcpp::Node>& node, const char* topic,
    const rclcpp::QoS& qos, const rosidl_message_type_support_t& type, Any (*make)(),
    void* receiver, void (*deliver)(void*, const Any&));
std::shared_ptr<Output> bind_output(const std::shared_ptr<rclcpp::Node>& node, const char* topic,
    const rosidl_message_type_support_t& type, const rclcpp::QoS& qos,
    drdds::msg::JointsDataCmd_<std::allocator<void>>*);
void send(const std::shared_ptr<Output>&, const void*);

template<class Msg>
using Input = TypedInput;

template<class Msg>
class TypedOutput {
    std::shared_ptr<Output> impl_;
public:
    explicit TypedOutput(std::shared_ptr<Output> impl) : impl_(std::move(impl)) {}
    void publish(const Msg& msg) { send(impl_, &msg); }
};

template<class Msg>
std::shared_ptr<TypedOutput<Msg>> advertise(
    const std::shared_ptr<rclcpp::Node>& node, const char* topic, const rclcpp::QoS& qos) {
    auto pub = bind_output(node, topic, message_support<Msg>(),
                           qos, static_cast<Msg*>(nullptr));
    return std::make_shared<TypedOutput<Msg>>(std::move(pub));
}

template<class Msg, auto Method, class Receiver>
std::shared_ptr<Input<Msg>> subscribe(
    const std::shared_ptr<rclcpp::Node>& node, const char* topic, const rclcpp::QoS& qos, Receiver* receiver) {
    return bind_input(
        node, topic, qos, message_support<Msg>(),
        []() -> std::shared_ptr<void> { return std::make_shared<Msg>(); },
        receiver, [](void* ptr, const std::shared_ptr<void>& v) {
            (static_cast<Receiver*>(ptr)->*Method)(std::static_pointer_cast<Msg>(v));
        });
}
#else
template<class Msg>
using Input = rclcpp::Subscription<Msg>;

template<class Msg>
using TypedOutput = rclcpp::Publisher<Msg>;

template<class Msg>
std::shared_ptr<TypedOutput<Msg>> advertise(
    const rclcpp::Node::SharedPtr& node, const char* topic, const rclcpp::QoS& qos) {
    return node->create_publisher<Msg>(topic, qos);
}

template<class Msg, auto Method, class Receiver>
std::shared_ptr<Input<Msg>> subscribe(
    const rclcpp::Node::SharedPtr& node, const char* topic, const rclcpp::QoS& qos, Receiver* receiver) {
    return node->create_subscription<Msg>(topic, qos, [receiver](std::shared_ptr<Msg> value) {
        (receiver->*Method)(std::move(value));
    });
}
#endif

}  // namespace s10_ros
