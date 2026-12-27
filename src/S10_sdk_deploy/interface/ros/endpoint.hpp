#pragma once

#include "remote.hpp"
#include <functional>
#include <rosidl_runtime_c/message_type_support_struct.h>

namespace s10::ros::detail {
// Keep the native type support, constructor and loan-copy operation together.
// The control topic and callback use the same ROS message type.
using AnyMessage = std::shared_ptr<void>;
using Sink = std::function<void(AnyMessage)>;
struct Binding {
    const rosidl_message_type_support_t* support;
    AnyMessage (*create)();
    AnyMessage (*copy)(const void*);
};

RemoteListener MakeRemoteListener(const Node&, const char*, const Binding&, Sink);
}  // namespace s10::ros::detail
