// rcl_shim.hpp
// Lightweight drop-in replacement for the small rclcpp surface used by this
// package (Node / Publisher / Subscription / spin / spin_some / ok / init /
// shutdown / Time). Implemented directly on the rcl C API to avoid the heavy
// rclcpp C++ template header chain, which dominates cold compile time.
// Functional behaviour mirrors the rclcpp calls it replaces (default QoS
// depth 10, reliable; non-blocking take in spin_some; blocking loop in spin).
#pragma once

#include <memory>
#include <functional>
#include <string>
#include <vector>
#include <chrono>
#include <thread>
#include <cstdio>
#include <unistd.h>

#include <rcl/rcl.h>
#include <rmw/types.h>
#include <rcutils/error_handling.h>
#include <builtin_interfaces/msg/time.hpp>
#include <rosidl_runtime_cpp/traits.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>

namespace rclcpp {

namespace detail {
inline rcl_context_t & context() {
  static rcl_context_t ctx = rcl_get_zero_initialized_context();
  return ctx;
}
inline rcl_allocator_t & allocator() {
  static rcl_allocator_t a = rcl_get_default_allocator();
  return a;
}
inline bool & initialized() {
  static bool flag = false;
  return flag;
}
inline void log_rcl_error(const char * what) {
  std::fprintf(stderr, "[rcl_shim] %s failed: %s\n", what,
               rcutils_get_error_string().str);
  rcutils_reset_error();
}
}  // namespace detail

inline void init(int argc, char const * const argv[]) {
  rcl_init_options_t ops = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&ops, detail::allocator()) != RCL_RET_OK) {
    detail::log_rcl_error("rcl_init_options_init");
    return;
  }
  if (rcl_init(argc, argv, &ops, &detail::context()) != RCL_RET_OK) {
    detail::log_rcl_error("rcl_init");
    return;
  }
  detail::initialized() = true;
}

inline bool ok() {
  return detail::initialized() && rcl_context_is_valid(&detail::context());
}

inline void shutdown() {
  if (detail::initialized()) {
    rcl_shutdown(&detail::context());
  }
}

class Node;

class SubscriptionBase {
public:
  virtual ~SubscriptionBase() = default;
  // Takes at most one message; returns true if one was dispatched.
  virtual bool take_and_dispatch() = 0;
};

template <typename MessageT>
class Publisher {
public:
  using SharedPtr = std::shared_ptr<Publisher<MessageT>>;
public:
  Publisher(rcl_node_t * node, const std::string & topic) : node_(node) {
    rcl_publisher_options_t opts = rcl_publisher_get_default_options();
    if (rcl_publisher_init(&pub_, node,
                           rosidl_typesupport_cpp::get_message_type_support_handle<MessageT>(),
                           topic.c_str(), &opts) != RCL_RET_OK) {
      detail::log_rcl_error("rcl_publisher_init");
    }
  }
  ~Publisher() {
    if (rcl_publisher_fini(&pub_, node_) != RCL_RET_OK) {
      detail::log_rcl_error("rcl_publisher_fini");
    }
  }
  void publish(const MessageT & msg) {
    if (rcl_publish(&pub_, &msg, nullptr) != RCL_RET_OK) {
      detail::log_rcl_error("rcl_publish");
    }
  }
private:
  rcl_publisher_t pub_ = rcl_get_zero_initialized_publisher();
  rcl_node_t * node_ = nullptr;
};

template <typename MessageT>
class Subscription : public SubscriptionBase {
public:
  using SharedPtr = std::shared_ptr<Subscription<MessageT>>;
  using CallbackT = std::function<void(std::shared_ptr<MessageT>)>;
  Subscription(rcl_node_t * node, const std::string & topic, CallbackT cb)
  : node_(node), cb_(std::move(cb)) {
    rcl_subscription_options_t opts = rcl_subscription_get_default_options();
    if (rcl_subscription_init(&sub_, node,
                              rosidl_typesupport_cpp::get_message_type_support_handle<MessageT>(),
                              topic.c_str(), &opts) != RCL_RET_OK) {
      detail::log_rcl_error("rcl_subscription_init");
    }
  }
  ~Subscription() {
    if (rcl_subscription_fini(&sub_, node_) != RCL_RET_OK) {
      detail::log_rcl_error("rcl_subscription_fini");
    }
  }
  bool take_and_dispatch() override {
    auto msg = std::make_shared<MessageT>();
    rmw_message_info_t info;
    rcl_ret_t ret = rcl_take(&sub_, msg.get(), &info, nullptr);
    if (ret != RCL_RET_OK) {
      if (ret != RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
        detail::log_rcl_error("rcl_take");
      }
      return false;
    }
    if (cb_) {
      cb_(msg);
    }
    return true;
  }
private:
  rcl_subscription_t sub_ = rcl_get_zero_initialized_subscription();
  rcl_node_t * node_ = nullptr;
  CallbackT cb_;
};

class Node {
public:
  using SharedPtr = std::shared_ptr<Node>;

  Node(const std::string & name) {
    rcl_node_options_t opts = rcl_node_get_default_options();
    if (rcl_node_init(&node_, name.c_str(), "", &detail::context(), &opts) != RCL_RET_OK) {
      detail::log_rcl_error("rcl_node_init");
    }
  }
  ~Node() {
    if (rcl_node_fini(&node_) != RCL_RET_OK) {
      detail::log_rcl_error("rcl_node_fini");
    }
  }
  Node(const Node &) = delete;
  Node & operator=(const Node &) = delete;

  template <typename MessageT>
  std::shared_ptr<Publisher<MessageT>> create_publisher(const std::string & topic, size_t) {
    return std::make_shared<Publisher<MessageT>>(&node_, topic);
  }

  template <typename MessageT, typename CallbackT>
  std::shared_ptr<Subscription<MessageT>> create_subscription(const std::string & topic, size_t, CallbackT && cb) {
    auto sub = std::make_shared<Subscription<MessageT>>(&node_, topic, std::forward<CallbackT>(cb));
    subs_.push_back(sub);
    return sub;
  }

  void spin_some() {
    for (auto & sub : subs_) {
      while (sub->take_and_dispatch()) {
      }
    }
  }

  void spin() {
    while (ok()) {
      bool any = false;
      for (auto & sub : subs_) {
        any |= sub->take_and_dispatch();
      }
      if (!any) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }

private:
  rcl_node_t node_ = rcl_get_zero_initialized_node();
  std::vector<std::shared_ptr<SubscriptionBase>> subs_;
};

inline void spin_some(const Node::SharedPtr & node) {
  if (node) {
    node->spin_some();
  }
}

inline void spin(const Node::SharedPtr & node) {
  if (node) {
    node->spin();
  }
}

class Time {
public:
  Time(const builtin_interfaces::msg::Time & t)
  : seconds_(static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9) {}
  double seconds() const { return seconds_; }
private:
  double seconds_;
};

}  // namespace rclcpp
