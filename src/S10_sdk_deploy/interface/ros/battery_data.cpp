#ifdef S10_CONTROLLER_INPUTS
#include "sensor_endpoint.hpp"
#include <drdds/msg/battery_data.hpp>
namespace s10::ros::detail {
template std::shared_ptr<rclcpp::SubscriptionBase> AddSensor<drdds::msg::BatteryData>(
    const Node&, const char*, const rclcpp::QoS&, Callback<drdds::msg::BatteryData>);
}  // namespace s10::ros::detail
#else
#include "subscribe.hpp"
#include <drdds/msg/battery_data.hpp>

#if RCLCPP_VERSION_MAJOR == 28
#include <cstdint>
#include <rclcpp/experimental/intra_process_manager.hpp>
extern template std::uint64_t rclcpp::experimental::IntraProcessManager::add_subscription<
    drdds::msg::BatteryData>(rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr);
#endif

namespace s10::ros {
using BatteryData = drdds::msg::BatteryData;
template std::shared_ptr<rclcpp::Subscription<BatteryData>> Subscribe<BatteryData>(
    const Node&, const char*, const rclcpp::QoS&, std::function<void(std::shared_ptr<BatteryData>)>);
}  // namespace s10::ros
#endif
