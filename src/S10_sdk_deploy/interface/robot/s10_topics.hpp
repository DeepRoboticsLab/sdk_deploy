#pragma once
#include <functional>
#include <memory>
#include <string>
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#ifdef S10_FIXED_CALLBACK
namespace rclcpp {
class Node;
template<class T, class Allocator> class Publisher;
}
#else
#include "rclcpp/rclcpp.hpp"
#endif

namespace s10 {
using Node = std::shared_ptr<rclcpp::Node>;
template<class T> using Sender = std::shared_ptr<rclcpp::Publisher<T, std::allocator<void>>>;
template<class T> using Callback = std::function<void(std::shared_ptr<T>)>;
#ifdef S10_FIXED_CALLBACK
template<class T> class Subscription;
void spin(const Node&);
void spin_some(const Node&);
template<class T> std::shared_ptr<Subscription<T>> subscribe(
    rclcpp::Node&, const std::string&, const rclcpp::QoS&, Callback<T>);
template<class T> Sender<T> advertise(rclcpp::Node&, const std::string&, const rclcpp::QoS&);
template<class T> void publish(const Sender<T>&, const T&);
#else
using rclcpp::spin;
using rclcpp::spin_some;
template<class T> using Subscription = rclcpp::Subscription<T>;
template<class T, class F> std::shared_ptr<Subscription<T>> subscribe(
    rclcpp::Node& node, const std::string& name, const rclcpp::QoS& qos, F&& callback) {
    return node.create_subscription<T>(name, qos, std::forward<F>(callback));
}
template<class T> Sender<T> advertise(
    rclcpp::Node& node, const std::string& name, const rclcpp::QoS& qos) {
    return node.create_publisher<T>(name, qos);
}
template<class T> void publish(const Sender<T>& publisher, const T& msg) {
    publisher->publish(msg);
}
#endif
}  // namespace s10
