// Instantiate all six endpoints without the controller, ONNX or Eigen headers.
#include "s10_topics.hpp"
#ifdef S10_FIXED_CALLBACK
#include <stdexcept>
#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher_factory.hpp"
#include "rclcpp/subscription_base.hpp"
#include "rclcpp/subscription_factory.hpp"
#include "drdds/msg/joints_data.hpp"
#include "drdds/msg/joints_data_cmd.hpp"
#include "drdds/msg/imu_data.hpp"
#include "drdds/msg/battery_data.hpp"
#include "drdds/msg/steer.hpp"
#include "std_msgs/msg/string.hpp"

namespace s10 {
void spin(const Node& node) { rclcpp::spin(node); }
void spin_some(const Node& node) { rclcpp::spin_some(node); }

// The stock SDK node uses inter-process delivery, a SharedPtr<T> callback
// and the default allocator. Keep all type-dependent work in Subscription<T>.
static rcl_subscription_options_t input_options(const rclcpp::QoS& qos) {
    // Humble SDK defaults: native allocator, no filter, normal network flow.
    auto options = rcl_subscription_get_default_options();
    options.allocator = rcl_get_default_allocator();
    options.qos = qos.get_rmw_qos_profile();
    options.rmw_subscription_options.ignore_local_publications = false;
    options.rmw_subscription_options.require_unique_network_flow_endpoints =
        RMW_UNIQUE_NETWORK_FLOW_ENDPOINTS_NOT_REQUIRED;
    return options;
}

class NativeInput : public rclcpp::SubscriptionBase {
protected:
    NativeInput(rclcpp::node_interfaces::NodeBaseInterface* node,
                const rosidl_message_type_support_t& type, const std::string& topic,
                const rcl_subscription_options_t& options)
        : SubscriptionBase(node, type, topic, options, false) {
        try {
            add_event_handler([this](rclcpp::QOSRequestedIncompatibleQoSInfo& info) {
                default_incompatible_qos_callback(info);
            }, RCL_SUBSCRIPTION_REQUESTED_INCOMPATIBLE_QOS);
        } catch (const rclcpp::UnsupportedEventTypeException&) {
            // The RMW may not offer this optional notification.
        }
    }
public:
    void return_message(std::shared_ptr<void>& msg) override { msg.reset(); }
    std::shared_ptr<rclcpp::SerializedMessage> create_serialized_message() override {
        return std::make_shared<rclcpp::SerializedMessage>(0);
    }
    void return_serialized_message(std::shared_ptr<rclcpp::SerializedMessage>& msg) override {
        msg.reset();
    }
    void handle_serialized_message(const std::shared_ptr<rclcpp::SerializedMessage>&,
                                   const rclcpp::MessageInfo&) override {
        throw std::logic_error("S10 expects native ROS messages");
    }
};

template<class T>
class Subscription final : public NativeInput {
public:
    Subscription(rclcpp::node_interfaces::NodeBaseInterface* node,
                 const std::string& topic, const rclcpp::QoS& qos, Callback<T> fn)
        : NativeInput(node, rclcpp::get_message_type_support_handle<T>(), topic,
              input_options(qos)),
          callback_(std::move(fn)) {}
    std::shared_ptr<void> create_message() override { return std::make_shared<T>(); }
    void handle_message(std::shared_ptr<void>& msg, const rclcpp::MessageInfo&) override {
        callback_(std::static_pointer_cast<T>(msg));
    }
    void handle_loaned_message(void* msg, const rclcpp::MessageInfo&) override {
        callback_(std::shared_ptr<T>(static_cast<T*>(msg), [](T*) noexcept {}));
    }
private:
    Callback<T> callback_;
};

template<class T>
std::shared_ptr<Subscription<T>> subscribe(
    rclcpp::Node& node, const std::string& name, const rclcpp::QoS& qos, Callback<T> callback) {
    auto topics = node.get_node_topics_interface();
    rclcpp::SubscriptionFactory factory{
        [fn = std::move(callback)](rclcpp::node_interfaces::NodeBaseInterface* base,
                                  const std::string& topic, const rclcpp::QoS& profile) {
            return std::make_shared<Subscription<T>>(base, topic, profile, fn);
        }};
    auto sub = topics->create_subscription(name, factory, qos);
    topics->add_subscription(sub, nullptr);
    return std::static_pointer_cast<Subscription<T>>(sub);
}

template std::shared_ptr<Subscription<drdds::msg::JointsData>> subscribe<drdds::msg::JointsData>(
    rclcpp::Node&, const std::string&, const rclcpp::QoS&, Callback<drdds::msg::JointsData>);
template std::shared_ptr<Subscription<drdds::msg::ImuData>> subscribe<drdds::msg::ImuData>(
    rclcpp::Node&, const std::string&, const rclcpp::QoS&, Callback<drdds::msg::ImuData>);
template std::shared_ptr<Subscription<drdds::msg::BatteryData>> subscribe<drdds::msg::BatteryData>(
    rclcpp::Node&, const std::string&, const rclcpp::QoS&, Callback<drdds::msg::BatteryData>);
template std::shared_ptr<Subscription<drdds::msg::Steer>> subscribe<drdds::msg::Steer>(
    rclcpp::Node&, const std::string&, const rclcpp::QoS&, Callback<drdds::msg::Steer>);
template std::shared_ptr<Subscription<std_msgs::msg::String>> subscribe<std_msgs::msg::String>(
    rclcpp::Node&, const std::string&, const rclcpp::QoS&, Callback<std_msgs::msg::String>);

template<class T>
Sender<T> advertise(rclcpp::Node& node, const std::string& name, const rclcpp::QoS& qos) {
    auto topics = node.get_node_topics_interface();
    auto factory = rclcpp::create_publisher_factory<T, std::allocator<void>, rclcpp::Publisher<T>>(
        rclcpp::PublisherOptions{});
    auto pub = topics->create_publisher(name, factory, qos);
    topics->add_publisher(pub, nullptr);
    return std::static_pointer_cast<rclcpp::Publisher<T>>(pub);
}

template<class T>
void publish(const Sender<T>& publisher, const T& msg) { publisher->publish(msg); }

template Sender<drdds::msg::JointsDataCmd> advertise<drdds::msg::JointsDataCmd>(
    rclcpp::Node&, const std::string&, const rclcpp::QoS&);
template void publish(const Sender<drdds::msg::JointsDataCmd>&, const drdds::msg::JointsDataCmd&);
}  // namespace s10
#endif

#ifdef S10_BUILD_INTERNAL_LIGHT_QW_HEADER
namespace interface {
std::shared_ptr<rclcpp::Node> make_default_node() {
    return std::make_shared<rclcpp::Node>("rl_deploy");
}
}
#endif
