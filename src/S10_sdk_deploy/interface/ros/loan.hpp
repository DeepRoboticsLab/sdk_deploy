#pragma once

#if __has_include(<rclcpp/version.h>)
#include <rclcpp/version.h>
#endif
#include <memory>
#include <utility>

// Beginning with rclcpp 28.1.23, ownership of an incoming loan moves
// from the executor to the subscription. Older Jazzy and Humble executors
// still return it immediately after handle_loaned_message().
#if RCLCPP_VERSION_MAJOR == 28 && \
    (RCLCPP_VERSION_MINOR > 1 || (RCLCPP_VERSION_MINOR == 1 && RCLCPP_VERSION_PATCH >= 23))
#define S10_LISTENER_OWNS_LOAN 1
#include <rcl/subscription.h>
#include <rcl/error_handling.h>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

namespace s10::ros::detail {
inline std::shared_ptr<void> OwnLoan(std::shared_ptr<rcl_subscription_t> handle, void* data) {
    return {data, [handle = std::move(handle)](void* sample) noexcept {
        if (!sample) return;
        if (rcl_return_loaned_message_from_subscription(handle.get(), sample) != RCL_RET_OK) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to release ROS message loan: %s",
                         rcl_get_error_string().str);
            rcl_reset_error();
        }
    }};
}
}  // namespace s10::ros::detail
#endif
