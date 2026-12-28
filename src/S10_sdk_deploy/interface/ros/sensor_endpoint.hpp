#pragma once
#include "transport.hpp"
#include "loan.hpp"
#include <rclcpp/message_memory_strategy.hpp>
#include <tracetools/tracetools.h>
#include <tracetools/utils.hpp>
#include <cstdlib>
#include <rclcpp/subscription_base.hpp>
#include <rclcpp/subscription_options.hpp>
#include <rclcpp/serialization.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>

#ifdef S10_JAZZY
#define S10_SENSOR_TRACE TRACETOOLS_TRACEPOINT
#else
#define S10_SENSOR_TRACE TRACEPOINT
#endif

namespace s10::ros::detail {
rclcpp::node_interfaces::NodeBaseInterface* Base(const Topics&);
void Register(const Topics&, std::shared_ptr<rclcpp::SubscriptionBase>, const rclcpp::SubscriptionOptions&);

// Private to the executable: its node is constructed with the default
// options and uses a single shared-message callback signature.
template<class Message>
class Sensor final : public rclcpp::SubscriptionBase {
    using Strategy = rclcpp::message_memory_strategy::MessageMemoryStrategy<Message>;
    using Bytes = std::shared_ptr<rclcpp::SerializedMessage>;
    typename Strategy::SharedPtr storage_ = Strategy::create_default();
    Callback<Message> callback_;
public:
    Sensor(rclcpp::node_interfaces::NodeBaseInterface* base, const char* topic, const rclcpp::QoS& qos,
           const rclcpp::SubscriptionOptions& options, Callback<Message> callback)
        : SubscriptionBase(base, *rosidl_typesupport_cpp::get_message_type_support_handle<Message>(),
#ifdef S10_JAZZY
              topic, options.to_rcl_subscription_options(qos), options.event_callbacks,
              options.use_default_callbacks) {
#else
              topic, options.to_rcl_subscription_options<Message>(qos)) {
        // Humble registers the default incompatible-QoS event on the
        // typed subscription rather than in the SubscriptionBase constructor.
        if (options.use_default_callbacks) {
            try {
                this->add_event_handler([this](rclcpp::QOSRequestedIncompatibleQoSInfo& info) {
                    this->default_incompatible_qos_callback(info);
                }, RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS);
            } catch (const rclcpp::UnsupportedEventTypeException&) {
                // Some RMW implementations do not provide this event.
            }
        }
#endif
        S10_SENSOR_TRACE(rclcpp_subscription_init, static_cast<const void*>(get_subscription_handle().get()),
                         static_cast<const void*>(this));
        S10_SENSOR_TRACE(rclcpp_subscription_callback_added, static_cast<const void*>(this),
                         static_cast<const void*>(&callback_));
        callback_ = std::move(callback);
#ifndef TRACETOOLS_DISABLED
#ifdef S10_JAZZY
        if (TRACETOOLS_TRACEPOINT_ENABLED(rclcpp_callback_register)) {
            auto* symbol = tracetools::get_symbol(callback_);
            TRACETOOLS_DO_TRACEPOINT(rclcpp_callback_register, static_cast<const void*>(&callback_), symbol);
            std::free(symbol);
        }
#else
        S10_SENSOR_TRACE(rclcpp_callback_register, static_cast<const void*>(&callback_),
                         tracetools::get_symbol(callback_));
#endif
#endif
    }
    std::shared_ptr<void> create_message() override { return storage_->borrow_message(); }
    void return_message(std::shared_ptr<void>& msg) override {
        auto typed = std::static_pointer_cast<Message>(msg);
        storage_->return_message(typed);
    }
    Bytes create_serialized_message() override { return storage_->borrow_serialized_message(); }
    void return_serialized_message(Bytes& bytes) override { storage_->return_serialized_message(bytes); }

    void handle_message(std::shared_ptr<void>& msg, const rclcpp::MessageInfo& info) override {
        if (matches_any_intra_process_publishers(&info.get_rmw_message_info().publisher_gid)) return;
        S10_SENSOR_TRACE(callback_start, static_cast<const void*>(&callback_), false);
        callback_(std::static_pointer_cast<Message>(msg));
        S10_SENSOR_TRACE(callback_end, static_cast<const void*>(&callback_));
    }
    void handle_loaned_message(void* loan, const rclcpp::MessageInfo& info) override {
#ifdef S10_LISTENER_OWNS_LOAN
        auto msg = OwnLoan(get_subscription_handle(), loan);
#else
        std::shared_ptr<void> msg = std::make_shared<Message>(*static_cast<const Message*>(loan));
#endif
        handle_message(msg, info);
    }
    void handle_serialized_message(const Bytes& bytes, const rclcpp::MessageInfo& info) override {
        auto msg = storage_->borrow_message();
        rclcpp::Serialization<Message>().deserialize_message(bytes.get(), msg.get());
        callback_(std::move(msg));
    }
#ifdef S10_JAZZY
    using Dynamic = rclcpp::dynamic_typesupport::DynamicMessage::SharedPtr;
    using Type = rclcpp::dynamic_typesupport::DynamicMessageType::SharedPtr;
    using Support = rclcpp::dynamic_typesupport::DynamicSerializationSupport::SharedPtr;
    [[noreturn]] static void StaticType() {
        throw rclcpp::exceptions::UnimplementedError("Sensor topics are statically typed");
    }
    Type get_shared_dynamic_message_type() override { StaticType(); }
    Dynamic get_shared_dynamic_message() override { StaticType(); }
    Support get_shared_dynamic_serialization_support() override { StaticType(); }
    Dynamic create_dynamic_message() override { StaticType(); }
    void return_dynamic_message(Dynamic&) override { StaticType(); }
    void handle_dynamic_message(const Dynamic&, const rclcpp::MessageInfo&) override { StaticType(); }
#endif
};

template<class Message>
std::shared_ptr<rclcpp::SubscriptionBase> AddSensor(
    const Node& node, const char* topic, const rclcpp::QoS& qos, Callback<Message> callback) {
    const rclcpp::SubscriptionOptions options;
    const auto topics = GetTopics(node);
    auto sensor = std::make_shared<Sensor<Message>>(Base(topics), topic, qos, options, std::move(callback));
    Register(topics, sensor, options);
    return sensor;
}
}  // namespace s10::ros::detail

#undef S10_SENSOR_TRACE
