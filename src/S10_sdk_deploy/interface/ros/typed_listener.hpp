#pragma once

#include "endpoint.hpp"
#include "loan.hpp"

#include <rclcpp/serialization.hpp>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/subscription_options.hpp>

namespace s10::ros::detail {
// The two remote inputs use the same ownership model: one ROS message type,
// a default allocator and a shared-pointer callback on the node's executor.
// Keep that contract explicit instead of instantiating every callback form.
class TypedListener final : public rclcpp::SubscriptionBase {
    using Serialized = std::shared_ptr<rclcpp::SerializedMessage>;
    Binding type_;
    Sink callback_;

public:
    TypedListener(rclcpp::node_interfaces::NodeBaseInterface* base, const char* name,
                  const rclcpp::QoS& qos, const Binding& type, Sink callback)
        : SubscriptionBase(base, *type.support, name,
#ifdef S10_JAZZY
              rclcpp::SubscriptionOptions{}.to_rcl_subscription_options(qos), {}, true),
#else
              rclcpp::SubscriptionOptions{}.to_rcl_subscription_options<void>(qos)),
#endif
          type_(type), callback_(std::move(callback)) {
#ifndef S10_JAZZY
        try {
            add_event_handler([this](rclcpp::QOSRequestedIncompatibleQoSInfo& info) {
                default_incompatible_qos_callback(info);
            }, RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS);
        } catch (const rclcpp::UnsupportedEventTypeException&) {
            // This event is optional on some RMW implementations.
        }
#endif
    }

    std::shared_ptr<void> create_message() override { return type_.create(); }
    void return_message(std::shared_ptr<void>& msg) override { msg.reset(); }
    Serialized create_serialized_message() override {
        return std::make_shared<rclcpp::SerializedMessage>();
    }
    void return_serialized_message(Serialized& msg) override { msg.reset(); }

    void handle_message(std::shared_ptr<void>& msg, const rclcpp::MessageInfo&) override {
        callback_(msg);
    }
    void handle_loaned_message(void* msg, const rclcpp::MessageInfo&) override {
#ifdef S10_LISTENER_OWNS_LOAN
        callback_(OwnLoan(get_subscription_handle(), msg));
#else
        // Older executors reclaim the sample as soon as this function returns.
        callback_(type_.copy(msg));
#endif
    }
    void handle_serialized_message(const Serialized& bytes, const rclcpp::MessageInfo&) override {
        auto msg = type_.create();
        rclcpp::SerializationBase(type_.support).deserialize_message(bytes.get(), msg.get());
        callback_(std::move(msg));
    }

#ifdef S10_JAZZY
    // Like rclcpp::Subscription for ROS_MESSAGE, there is no dynamic type.
    using Dynamic = rclcpp::dynamic_typesupport::DynamicMessage::SharedPtr;
    using DynamicType = rclcpp::dynamic_typesupport::DynamicMessageType::SharedPtr;
    using DynamicSupport = rclcpp::dynamic_typesupport::DynamicSerializationSupport::SharedPtr;
    [[noreturn]] static void Unsupported() {
        throw rclcpp::exceptions::UnimplementedError("This listener has a static ROS message type");
    }
    DynamicType get_shared_dynamic_message_type() override { Unsupported(); }
    Dynamic get_shared_dynamic_message() override { Unsupported(); }
    DynamicSupport get_shared_dynamic_serialization_support() override { Unsupported(); }
    Dynamic create_dynamic_message() override { Unsupported(); }
    void return_dynamic_message(Dynamic&) override { Unsupported(); }
    void handle_dynamic_message(const Dynamic&, const rclcpp::MessageInfo&) override { Unsupported(); }
#endif
};
}  // namespace s10::ros::detail
