#include "transport.hpp"
#include <drdds/msg/joints_data_cmd.hpp>
#include <rclcpp/node_interfaces/node_topics_interface.hpp>
#include <rclcpp/publisher.hpp>

namespace s10::ros {
static_assert(std::is_same_v<CommandPtr, rclcpp::Publisher<drdds::msg::JointsDataCmd>::SharedPtr>);
CommandPtr CommandPublisher(const Node& node) {
    const rclcpp::PublisherOptions options;
    auto topics = GetTopics(node);
    auto* base = topics->get_node_base_interface();
    const std::string topic = "/JOINTS_CMD";
    const rclcpp::QoS qos(10);
    auto publisher = std::make_shared<Commands>(base, topic, qos, options);
    publisher->post_init_setup(base, topic, qos, options);
    topics->add_publisher(publisher, options.callback_group);
    return publisher;
}

void Publish(const CommandPtr& pub, const drdds::msg::JointsDataCmd& msg) {
    pub->publish(msg);
}
}  // namespace s10::ros
