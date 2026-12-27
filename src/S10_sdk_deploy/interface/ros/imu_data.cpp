#include "subscribe.hpp"
#include <drdds/msg/imu_data.hpp>

#if RCLCPP_VERSION_MAJOR == 28
#include <cstdint>
#include <rclcpp/experimental/intra_process_manager.hpp>
extern template std::uint64_t rclcpp::experimental::IntraProcessManager::add_subscription<
    drdds::msg::ImuData>(rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr);
#endif

namespace s10::ros {
using ImuData = drdds::msg::ImuData;
template std::shared_ptr<rclcpp::Subscription<ImuData>> Subscribe<ImuData>(
    const Node&, const char*, const rclcpp::QoS&, std::function<void(std::shared_ptr<ImuData>)>);
}  // namespace s10::ros
