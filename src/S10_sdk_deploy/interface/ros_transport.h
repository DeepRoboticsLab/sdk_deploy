#pragma once

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <rosidl_typesupport_cpp/message_type_support.hpp>

namespace rclcpp { class Node; class SubscriptionBase; class PublisherBase; }

// The SDK uses the ordinary inter-process ROS transport and default callback
// group. Keep the type-independent executor/transport code in one translation
// unit instead of instantiating the complete rclcpp subscription machinery for
// each fixed SDK message type. Message layouts and ROS type support are unchanged.
namespace s10_ros {
using Node = std::shared_ptr<rclcpp::Node>;
using Subscription = std::shared_ptr<rclcpp::SubscriptionBase>;
using Message = std::shared_ptr<void>;
using Callback = std::function<void(const Message &)>;
using Factory = Message (*)();
using Copy = Message (*)(const void *);
enum class Reliability { Reliable, BestEffort };
// Default preserves the original SDK QoS. Set S10_SENSOR_RELIABILITY to
// best_effort only when the robot's JOINTS_DATA / IMU_DATA publishers require it.
Reliability SensorReliability();

void Init();
void Shutdown();
bool Ok();
Node CreateNode(const std::string &name);
void Spin(const Node &node);
void SpinSome(const Node &node);

Subscription SubscribeErased(const Node &node, const std::string &topic,
    size_t depth, const rosidl_message_type_support_t &type,
    Factory factory, Copy copy, Callback callback,
    Reliability reliability = Reliability::Reliable);
std::shared_ptr<rclcpp::PublisherBase> AdvertiseErased(const Node &node,
    const std::string &topic, size_t depth,
    const rosidl_message_type_support_t &type);
void PublishErased(const std::shared_ptr<rclcpp::PublisherBase> &publisher,
    const void *message);

template<class T, class F>
Subscription Subscribe(const Node &node, const std::string &topic,
                       size_t depth, F callback,
                       Reliability reliability = Reliability::Reliable) {
  return SubscribeErased(node, topic, depth,
    *rosidl_typesupport_cpp::get_message_type_support_handle<T>(),
    []() -> Message { return std::make_shared<T>(); },
    [](const void *p) -> Message { return std::make_shared<T>(*static_cast<const T *>(p)); },
    [callback = std::move(callback)](const Message &p) {
      callback(std::static_pointer_cast<T>(p));
    }, reliability);
}

template<class T> class Publisher {
 public:
  explicit Publisher(std::shared_ptr<rclcpp::PublisherBase> publisher)
    : publisher_(std::move(publisher)) {}
  void publish(const T &message) const { PublishErased(publisher_, &message); }
 private:
  std::shared_ptr<rclcpp::PublisherBase> publisher_;
};

template<class T>
std::shared_ptr<Publisher<T>> Advertise(const Node &node,
    const std::string &topic, size_t depth) {
  return std::make_shared<Publisher<T>>(AdvertiseErased(node, topic, depth,
    *rosidl_typesupport_cpp::get_message_type_support_handle<T>()));
}
}  // namespace s10_ros
