#include "ros_channels.h"
#include <rclcpp/node.hpp>
#include <rclcpp/publisher_options.hpp>
#include <rclcpp/version.h>
#include <rclcpp/executors.hpp>
namespace s10_ros {
void init() { rclcpp::init(0, nullptr); }
void shutdown() { rclcpp::shutdown(); }
bool ok() { return rclcpp::ok(); }
std::shared_ptr<rclcpp::Node> make_node() {
    return std::make_shared<rclcpp::Node>("rl_deploy");
}
void spin(const std::shared_ptr<rclcpp::Node>& node) { rclcpp::spin(node); }
void spin_some(const std::shared_ptr<rclcpp::Node>& node) { rclcpp::spin_some(node); }

#ifdef S10_COMPACT_ROS
// One dispatch class for the SDK's five typed inter-process callbacks. The
// executor still takes a real, correctly constructed ROS message (no CDR copy).
// NodeOptions in make_node() disable intra-process delivery and topic statistics.
class TypedInput final : public rclcpp::SubscriptionBase {
    using Any = std::shared_ptr<void>;
    using Serialized = std::shared_ptr<rclcpp::SerializedMessage>;
    using Dynamic = rclcpp::dynamic_typesupport::DynamicMessage::SharedPtr;
    Any (*make_)();
    void* receiver_;
    void (*deliver_)(void*, const Any&);

public:
    TypedInput(const rclcpp::Node::SharedPtr& node, const std::string& topic, const rclcpp::QoS& qos,
               const rosidl_message_type_support_t& type, Any (*make)(),
               void* receiver, void (*deliver)(void*, const Any&))
        : SubscriptionBase(node->get_node_base_interface().get(), type, topic,
                           rclcpp::SubscriptionOptions().to_rcl_subscription_options(qos),
                           {}, true, rclcpp::DeliveredMessageKind::ROS_MESSAGE),
          make_(make), receiver_(receiver), deliver_(deliver) {}

    Any create_message() override { return make_(); }
    void return_message(Any& value) override { value.reset(); }
    void handle_message(Any& value, const rclcpp::MessageInfo&) override { deliver_(receiver_, value); }
    void handle_loaned_message(void* ptr, const rclcpp::MessageInfo&) override {
        // As in Jazzy's typed subscription, keep the handle alive until the
        // last consumer releases the RMW loan, including exceptional exits.
#if RCLCPP_VERSION_GTE(28, 1, 23)
        Any value(ptr, [sub = get_subscription_handle()](void* raw) {
            if (raw && rcl_return_loaned_message_from_subscription(sub.get(), raw) != RCL_RET_OK) {
                RCLCPP_ERROR(rclcpp::get_logger("rl_deploy"), "Cannot return loan: %s",
                             rcl_get_error_string().str);
                rcl_reset_error();
            }
        });
#else
        // Older Jazzy executors return the loan immediately after dispatch.
        // These five SDK callbacks consume the data synchronously.
        Any value(ptr, [](void*) {});
#endif
        deliver_(receiver_, value);
    }

    // The executor selects the ROS_MESSAGE branch. No SDK callback accepts a
    // serialized or dynamic message. Never reinterpret those as a ROS struct.
    Serialized create_serialized_message() override {
        return std::make_shared<rclcpp::SerializedMessage>();
    }
    void return_serialized_message(Serialized& s) override { s.reset(); }
    [[noreturn]] static void wrong_kind() {
        throw std::logic_error("S10 typed subscription requires ROS_MESSAGE");
    }
    void handle_serialized_message(const Serialized&, const rclcpp::MessageInfo&) override { wrong_kind(); }
    rclcpp::dynamic_typesupport::DynamicMessageType::SharedPtr get_shared_dynamic_message_type() override { wrong_kind(); }
    Dynamic get_shared_dynamic_message() override { wrong_kind(); }
    rclcpp::dynamic_typesupport::DynamicSerializationSupport::SharedPtr
    get_shared_dynamic_serialization_support() override { wrong_kind(); }
    Dynamic create_dynamic_message() override { wrong_kind(); }
    void return_dynamic_message(Dynamic&) override { wrong_kind(); }
    void handle_dynamic_message(const Dynamic&, const rclcpp::MessageInfo&) override { wrong_kind(); }
};

std::shared_ptr<TypedInput> bind_input(const std::shared_ptr<rclcpp::Node>& node, const char* topic,
    const rclcpp::QoS& qos, const rosidl_message_type_support_t& type, Any (*make)(),
    void* receiver, void (*deliver)(void*, const Any&)) {
    const auto& options = node->get_node_options();
    if (options.use_intra_process_comms() || options.enable_topic_statistics()) {
        throw std::logic_error("Non-default node options require -DS10_COMPACT_ROS=OFF");
    }
    auto sub = std::make_shared<TypedInput>(node, topic, qos, type, make, receiver, deliver);
    node->get_node_topics_interface()->add_subscription(sub, nullptr);
    return sub;
}

class Output final : public rclcpp::PublisherBase {
public:
    Output(const rclcpp::Node::SharedPtr& node, const char* topic,
           const rosidl_message_type_support_t& type, rcl_publisher_options_t opts)
        : PublisherBase(node->get_node_base_interface().get(), topic, type, opts, {}, true) {}
};

std::shared_ptr<Output> bind_output(const std::shared_ptr<rclcpp::Node>& node, const char* topic,
    const rosidl_message_type_support_t& type, const rclcpp::QoS& qos,
    drdds::msg::JointsDataCmd_<std::allocator<void>>*) {
    using Msg = drdds::msg::JointsDataCmd_<std::allocator<void>>;
    auto opts = rclcpp::PublisherOptions().to_rcl_publisher_options<Msg>(qos);
    auto pub = std::make_shared<Output>(node, topic, type, opts);
    node->get_node_topics_interface()->add_publisher(pub, nullptr);
    return pub;
}

void send(const std::shared_ptr<Output>& output, const void* msg) {
    const auto pub = output->get_publisher_handle();
    const auto rc = rcl_publish(pub.get(), msg, nullptr);
    if (rc == RCL_RET_OK) return;
    if (rc == RCL_RET_PUBLISHER_INVALID && rcl_publisher_is_valid_except_context(pub.get())) {
        auto* context = rcl_publisher_get_context(pub.get());
        if (context && !rcl_context_is_valid(context)) {
            rcl_reset_error();
            return;
        }
    }
    rclcpp::exceptions::throw_from_rcl_error(rc, "S10 joint command publish failed");
}
#endif

}  // namespace s10_ros
