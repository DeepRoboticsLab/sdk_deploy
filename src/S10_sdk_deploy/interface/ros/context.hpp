#pragma once

#include <memory>
#include <string>

namespace rclcpp {
class Node;
class SubscriptionBase;
namespace node_interfaces { class NodeTopicsInterface; }
}

namespace s10::ros {
using Node = std::shared_ptr<rclcpp::Node>;
using Topics = std::shared_ptr<rclcpp::node_interfaces::NodeTopicsInterface>;

void Init();
void Shutdown();
Node MakeNode(const std::string& name);
Topics GetTopics(const Node& node);
void Spin(const Node& node);
void SpinSome(const Node& node);
bool Ok();
}  // namespace s10::ros
