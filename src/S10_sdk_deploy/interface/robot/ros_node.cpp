#include "ros_topics.h"
#include <drdds/msg/battery_data.hpp>
#include <drdds/msg/imu_data.hpp>
#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/steer.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>

namespace s10 {
void Init() { rclcpp::init(0, nullptr); }
NodePtr MakeNode() { return std::make_shared<rclcpp::Node>("rl_deploy"); }
bool Ok() { return rclcpp::ok(); }
// SIGINT may invalidate the context while the executor is being constructed.
static void RunExecutor(const NodePtr& node, bool once) {
    try {
        if (once) rclcpp::spin_some(node);
        else rclcpp::spin(node);
    } catch (const rclcpp::exceptions::RCLError&) {
        if (Ok()) throw;
    }
}
void Spin(const NodePtr& node) { RunExecutor(node, false); }
void SpinSome(const NodePtr& node) { RunExecutor(node, true); }
void Shutdown() { rclcpp::shutdown(); }

PublishJoints MakeJointPublisher(const NodePtr& node) {
    using Message = drdds::msg::JointsDataCmd;
    auto options = rcl_publisher_get_default_options();  // reliable, KeepLast(10)
    auto pub = std::make_shared<rclcpp::PublisherBase>(
        node->get_node_base_interface().get(), "/JOINTS_CMD",
        *rosidl_typesupport_cpp::get_message_type_support_handle<Message>(), options);
    node->get_node_topics_interface()->add_publisher(pub, nullptr);
    return [pub](const Message& msg) {
        auto rc = rcl_publish(pub->get_publisher_handle().get(), &msg, nullptr);
        if (rc == RCL_RET_PUBLISHER_INVALID && !Ok()) {
            rcl_reset_error();  // Shutdown raced the final control tick.
        } else if (rc != RCL_RET_OK) {
            rclcpp::exceptions::throw_from_rcl_error(rc, "Publishing /JOINTS_CMD");
        }
    };
}

// These five topics only need synchronous, read-only callbacks on the default
// executor. Avoid instantiating every AnySubscriptionCallback variant per type.
// rclcpp still owns the node, wait set, message take and loan return.
template<class Message>
class SensorSubscription final : public rclcpp::SubscriptionBase {
    using Callback = std::function<void(const Message&)>;
    Callback callback_;
public:
    SensorSubscription(const NodePtr& node, const char* topic, Callback cb,
                       const rcl_subscription_options_t& options)
        : SubscriptionBase(node->get_node_base_interface().get(),
                           *rosidl_typesupport_cpp::get_message_type_support_handle<Message>(),
                           topic, options), callback_(std::move(cb)) {}

    std::shared_ptr<void> create_message() override { return std::make_shared<Message>(); }
    void return_message(std::shared_ptr<void>& msg) override { msg.reset(); }

    void handle_message(std::shared_ptr<void>& msg, const rclcpp::MessageInfo&) override {
        callback_(*static_cast<const Message*>(msg.get()));
    }
    void handle_loaned_message(void* msg, const rclcpp::MessageInfo&) override {
        callback_(*static_cast<const Message*>(msg));
    }

    // SubscriptionBase is constructed in typed mode. Foxy has no
    // handle_serialized_message virtual, Humble requires it.
    std::shared_ptr<rclcpp::SerializedMessage> create_serialized_message() override {
        throw std::logic_error("S10 requires typed messages");
    }
    void handle_serialized_message(const std::shared_ptr<rclcpp::SerializedMessage>&,
                                   const rclcpp::MessageInfo&) {
        throw std::logic_error("S10 requires typed messages");
    }
    void return_serialized_message(std::shared_ptr<rclcpp::SerializedMessage>& msg) override {
        msg.reset();
    }
};

template<class Message>
SubscriptionPtr Subscribe(const NodePtr& node, const char* topic,
                          std::function<void(const Message&)> callback, rmw_qos_profile_t qos) {
    auto options = rcl_subscription_get_default_options();
    options.qos = qos;
    auto sub = std::make_shared<SensorSubscription<Message>>(node, topic, std::move(callback), options);
    node->get_node_topics_interface()->add_subscription(sub, nullptr);
    return sub;
}

#define S10_SUBSCRIPTION(T) \
    template SubscriptionPtr Subscribe<T>(const NodePtr&, const char*, \
                                           std::function<void(const T&)>, rmw_qos_profile_t)
S10_SUBSCRIPTION(drdds::msg::JointsData);
S10_SUBSCRIPTION(drdds::msg::ImuData);
S10_SUBSCRIPTION(drdds::msg::BatteryData);
S10_SUBSCRIPTION(drdds::msg::Steer);
S10_SUBSCRIPTION(std_msgs::msg::String);
#undef S10_SUBSCRIPTION
}
