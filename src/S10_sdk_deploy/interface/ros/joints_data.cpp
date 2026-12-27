#include "subscribe.hpp"
#include <drdds/msg/joints_data.hpp>

#if RCLCPP_VERSION_MAJOR == 28
#include <cstdint>
#include <rclcpp/experimental/intra_process_manager.hpp>
extern template std::uint64_t rclcpp::experimental::IntraProcessManager::add_subscription<
    drdds::msg::JointsData>(rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr);
#endif

namespace s10::ros {
using JointsData = drdds::msg::JointsData;
template std::shared_ptr<rclcpp::Subscription<JointsData>> Subscribe<JointsData>(
    const Node&, const char*, const rclcpp::QoS&, std::function<void(std::shared_ptr<JointsData>)>);
}  // namespace s10::ros
