#include "subscribe.hpp"
#include <rclcpp/executors.hpp>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/publisher_base.hpp>

namespace transport {
Node open() { return std::make_shared<rclcpp::Node>("rl_deploy"); }
void spin(const Node& node) { rclcpp::spin(node); }
void spin_some(const Node& node) { rclcpp::spin_some(node); }

class Input final : public rclcpp::SubscriptionBase {
    Allocate allocate_;
    Dispatch dispatch_;
    using Info = rclcpp::MessageInfo;
    using Serialized = std::shared_ptr<rclcpp::SerializedMessage>;
public:
    Input(rclcpp::Node& node, const char* name, size_t depth,
          const rosidl_message_type_support_t& type, Allocate alloc, Dispatch callback)
        : SubscriptionBase(node.get_node_base_interface().get(), type, name, options(depth)),
          allocate_(alloc), dispatch_(std::move(callback)) {
        try {
            add_event_handler([this](rclcpp::QOSRequestedIncompatibleQoSInfo& info) {
                default_incompatible_qos_callback(info);
            }, RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS);
        } catch (const rclcpp::UnsupportedEventTypeException&) {}
    }
    static rcl_subscription_options_t options(size_t depth) {
        auto opt = rcl_subscription_get_default_options();
        opt.qos = rclcpp::QoS(depth).get_rmw_qos_profile();
        return opt;
    }
    std::shared_ptr<void> create_message() override { return allocate_(); }
    void return_message(std::shared_ptr<void>& msg) override { msg.reset(); }
    void handle_message(std::shared_ptr<void>& msg, const Info&) override { dispatch_(msg); }
    void handle_loaned_message(void* msg, const Info&) override {
        dispatch_(std::shared_ptr<void>(msg, [](void*){}));
    }
    Serialized create_serialized_message() override { return std::make_shared<rclcpp::SerializedMessage>(); }
    void return_serialized_message(Serialized& msg) override { msg.reset(); }
    void handle_serialized_message(const Serialized&, const Info&) override {
        throw std::logic_error("S10 expects native ROS messages");
    }
};
Subscription listen(rclcpp::Node& node, const char* name, size_t depth,
                    const rosidl_message_type_support_t& type, Allocate alloc, Dispatch callback) {
    auto input = std::make_shared<Input>(node, name, depth, type, alloc, std::move(callback));
    node.get_node_topics_interface()->add_subscription(input, nullptr);
    return input;
}
class OutputBase final : public rclcpp::PublisherBase {
public:
    OutputBase(rclcpp::Node& node, const char* name, size_t depth, const rosidl_message_type_support_t& type)
        : PublisherBase(node.get_node_base_interface().get(), name, type, options(depth)) {
        try {
            add_event_handler([this](rclcpp::QOSOfferedIncompatibleQoSInfo& info) {
                default_incompatible_qos_callback(info);
            }, RCL_PUBLISHER_OFFERED_INCOMPATIBLE_QOS);
        } catch (const rclcpp::UnsupportedEventTypeException&) {}
    }
    static rcl_publisher_options_t options(size_t depth) {
        auto opt = rcl_publisher_get_default_options();
        opt.qos = rclcpp::QoS(depth).get_rmw_qos_profile();
        return opt;
    }
};
Publisher advertise(rclcpp::Node& node, const char* name, size_t depth, const rosidl_message_type_support_t& type) {
    auto output = std::make_shared<OutputBase>(node, name, depth, type);
    node.get_node_topics_interface()->add_publisher(output, nullptr);
    return output;
}
void send(const Publisher& pub, const void* msg) {
    auto result = rcl_publish(pub->get_publisher_handle().get(), msg, nullptr);
    if (result == RCL_RET_OK) return;
    if (result == RCL_RET_PUBLISHER_INVALID && !rclcpp::ok()) {
        rcl_reset_error();
        return;
    }
    rclcpp::exceptions::throw_from_rcl_error(result, "S10 publish failed");
}
}
