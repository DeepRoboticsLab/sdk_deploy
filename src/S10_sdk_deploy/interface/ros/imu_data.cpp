#include "subscribe.hpp"
#include <drdds/msg/imu_data.hpp>

namespace s10::ros {
using ImuData = drdds::msg::ImuData;
template std::shared_ptr<rclcpp::Subscription<ImuData>> Subscribe<ImuData>(
    const Node&, const char*, const rclcpp::QoS&, std::function<void(std::shared_ptr<ImuData>)>);
}  // namespace s10::ros
