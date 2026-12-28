#include "context.hpp"
#ifndef S10_LEGACY_RCLCPP
#include "typed_listener.hpp"
#endif

#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>

namespace s10::ros {
Node MakeNode(const std::string& name) { return std::make_shared<rclcpp::Node>(name); }
Topics GetTopics(const Node& node) { return node->get_node_topics_interface(); }
void Spin(const Node& node) { rclcpp::spin(node); }
void SpinSome(const Node& node) { rclcpp::spin_some(node); }
void Init() { rclcpp::init(0, nullptr); }
void Shutdown() { rclcpp::shutdown(); }
bool Ok() { return rclcpp::ok(); }
double Seconds(const builtin_interfaces::msg::Time& stamp) { return rclcpp::Time(stamp).seconds(); }

#ifndef S10_LEGACY_RCLCPP
namespace detail {
rclcpp::node_interfaces::NodeBaseInterface* Base(const Topics& topics) {
    return topics->get_node_base_interface();
}
void Register(const Topics& topics, std::shared_ptr<rclcpp::SubscriptionBase> listener,
              const rclcpp::SubscriptionOptions& options) {
    topics->add_subscription(listener, options.callback_group);
}

RemoteListener MakeRemoteListener(const Node& node, const char* topic,
                                  const Binding& type, Sink sink) {
    auto sub = std::make_shared<TypedListener>(
        node->get_node_base_interface().get(), topic, rclcpp::QoS(10), type, std::move(sink));
    node->get_node_topics_interface()->add_subscription(sub, nullptr);
    return sub;
}
}  // namespace detail
#endif
}  // namespace s10::ros
