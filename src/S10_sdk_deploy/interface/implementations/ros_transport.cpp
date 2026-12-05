#include "ros_transport.h"
#include <rclcpp/node.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/publisher_base.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp/exceptions.hpp>
#include <stdexcept>
#include <cstdlib>

namespace s10_ros {
namespace {
rcl_subscription_options_t SubscriptionOptions(size_t depth, Reliability reliability) {
  auto options = rcl_subscription_get_default_options();
  auto qos = rclcpp::QoS(depth);
  if (reliability == Reliability::BestEffort) qos.best_effort();
  options.qos = qos.get_rmw_qos_profile();
  return options;
}
rcl_publisher_options_t PublisherOptions(size_t depth) {
  auto options = rcl_publisher_get_default_options();
  options.qos = rclcpp::QoS(depth).get_rmw_qos_profile();
  return options;
}

class FixedSubscription final : public rclcpp::SubscriptionBase {
 public:
  FixedSubscription(const Node &node, const std::string &topic, size_t depth,
      const rosidl_message_type_support_t &type,
      Factory factory, Copy copy, Callback callback, Reliability reliability)
    : SubscriptionBase(node->get_node_base_interface().get(), type, topic,
                       SubscriptionOptions(depth, reliability)),
      factory_(factory), copy_(copy), callback_(std::move(callback)) {
    try {
      add_event_handler([this](rclcpp::QOSRequestedIncompatibleQoSInfo &info) {
        default_incompatible_qos_callback(info);
      }, RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS);
    } catch (const rclcpp::UnsupportedEventTypeException &) {}
  }
  Message create_message() override { return factory_(); }
  std::shared_ptr<rclcpp::SerializedMessage> create_serialized_message() override {
    return std::make_shared<rclcpp::SerializedMessage>();
  }
  void handle_message(Message &message, const rclcpp::MessageInfo &) override {
    callback_(message);
  }
  // Foxy has no serialized-message virtual, while Humble does. This declaration
  // overrides it where present, without requiring version-specific headers.
  void handle_serialized_message(const std::shared_ptr<rclcpp::SerializedMessage> &,
                                const rclcpp::MessageInfo &) {
    throw std::logic_error("fixed typed subscription received serialized data");
  }
  void handle_loaned_message(void *message, const rclcpp::MessageInfo &) override {
    // Own a copy so callbacks may retain their shared_ptr after RMW returns the loan.
    auto owned = copy_(message);
    callback_(owned);
  }
  void return_message(Message &message) override { message.reset(); }
  void return_serialized_message(std::shared_ptr<rclcpp::SerializedMessage> &message) override {
    message.reset();
  }
 private:
  Factory factory_;
  Copy copy_;
  Callback callback_;
};

class FixedPublisher final : public rclcpp::PublisherBase {
 public:
  FixedPublisher(const Node &node, const std::string &topic, size_t depth,
                 const rosidl_message_type_support_t &type)
    : PublisherBase(node->get_node_base_interface().get(), topic, type,
                    PublisherOptions(depth)) {
    try {
      add_event_handler([this](rclcpp::QOSOfferedIncompatibleQoSInfo &info) {
        default_incompatible_qos_callback(info);
      }, RCL_PUBLISHER_OFFERED_INCOMPATIBLE_QOS);
    } catch (const rclcpp::UnsupportedEventTypeException &) {}
  }
};
}

void Init() { rclcpp::init(0, nullptr); }
Reliability SensorReliability() {
  const char *value = std::getenv("S10_SENSOR_RELIABILITY");
  if (!value || std::string(value) == "reliable") return Reliability::Reliable;
  if (std::string(value) == "best_effort") return Reliability::BestEffort;
  throw std::invalid_argument("S10_SENSOR_RELIABILITY must be reliable or best_effort");
}
void Shutdown() { rclcpp::shutdown(); }
bool Ok() { return rclcpp::ok(); }
Node CreateNode(const std::string &name) { return Node(new rclcpp::Node(name)); }
void Spin(const Node &node) { rclcpp::spin(node); }
void SpinSome(const Node &node) { rclcpp::spin_some(node); }

Subscription SubscribeErased(const Node &node, const std::string &topic,
    size_t depth, const rosidl_message_type_support_t &type,
    Factory factory, Copy copy, Callback callback, Reliability reliability) {
  auto result = std::shared_ptr<FixedSubscription>(new FixedSubscription(node, topic, depth, type,
                                                   factory, copy, std::move(callback), reliability));
  node->get_node_topics_interface()->add_subscription(result, nullptr);
  return result;
}
std::shared_ptr<rclcpp::PublisherBase> AdvertiseErased(const Node &node,
    const std::string &topic, size_t depth, const rosidl_message_type_support_t &type) {
  auto result = std::shared_ptr<FixedPublisher>(new FixedPublisher(node, topic, depth, type));
  node->get_node_topics_interface()->add_publisher(result, nullptr);
  return result;
}
void PublishErased(const std::shared_ptr<rclcpp::PublisherBase> &publisher,
                   const void *message) {
  const auto ret = rcl_publish(publisher->get_publisher_handle().get(), message, nullptr);
  if (ret == RCL_RET_PUBLISHER_INVALID) {
    rcl_reset_error();
    if (!rclcpp::ok()) return;
  }
  if (ret != RCL_RET_OK) rclcpp::exceptions::throw_from_rcl_error(ret);
}
}  // namespace s10_ros
