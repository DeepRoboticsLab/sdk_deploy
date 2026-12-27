#include "subscribe.hpp"
#include <drdds/msg/joints_data.hpp>

namespace s10::ros {
using JointsData = drdds::msg::JointsData;
template std::shared_ptr<rclcpp::Subscription<JointsData>> Subscribe<JointsData>(
    const Node&, const char*, const rclcpp::QoS&, std::function<void(std::shared_ptr<JointsData>)>);
}  // namespace s10::ros
