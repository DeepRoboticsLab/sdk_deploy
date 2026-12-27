// Instantiate the three Jazzy registrations alongside the publisher.
// This moves template code generation only. The installed rclcpp code
// still creates, registers and dispatches each native subscription.
#include <rclcpp/version.h>
#if RCLCPP_VERSION_MAJOR == 28
#include <cstdint>
#include <rclcpp/experimental/intra_process_manager.hpp>
#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/imu_data.hpp>
#include <drdds/msg/battery_data.hpp>

template std::uint64_t rclcpp::experimental::IntraProcessManager::add_subscription<
    drdds::msg::JointsData>(rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr);
template std::uint64_t rclcpp::experimental::IntraProcessManager::add_subscription<
    drdds::msg::ImuData>(rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr);
template std::uint64_t rclcpp::experimental::IntraProcessManager::add_subscription<
    drdds::msg::BatteryData>(rclcpp::experimental::SubscriptionIntraProcessBase::SharedPtr);
#endif
