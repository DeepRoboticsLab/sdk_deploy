#include "subscribe.hpp"
#include <drdds/msg/battery_data.hpp>

namespace s10::ros {
using BatteryData = drdds::msg::BatteryData;
template std::shared_ptr<rclcpp::Subscription<BatteryData>> Subscribe<BatteryData>(
    const Node&, const char*, const rclcpp::QoS&, std::function<void(std::shared_ptr<BatteryData>)>);
}  // namespace s10::ros
