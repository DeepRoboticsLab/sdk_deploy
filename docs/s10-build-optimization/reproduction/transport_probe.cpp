#include "ros_transport.h"
#include <chrono>
#include <thread>
#include <vector>
#include <csignal>
#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/joints_data_cmd.hpp>
#include <drdds/msg/imu_data.hpp>
#include <drdds/msg/battery_data.hpp>
#include <drdds/msg/steer.hpp>
#include <std_msgs/msg/string.hpp>
#ifdef STANDARD_ROS
#include <rclcpp/rclcpp.hpp>
#endif

std::vector<s10_ros::Subscription> subscriptions;
std::vector<std::function<void()>> flush;
volatile std::sig_atomic_t stop_requested=0;
template<class T> void Echo(s10_ros::Node node, const std::string &name) {
  // Retain the callback's shared_ptr beyond spin_some, then publish it on the
  // following loop. This checks payload ownership as well as wire compatibility.
  auto queue=std::make_shared<std::vector<std::shared_ptr<T>>>();
  auto callback=[queue](std::shared_ptr<T> message) {queue->push_back(message);};
#ifdef STANDARD_ROS
  auto pub=node->create_publisher<T>("/probe/out/"+name,10);
  subscriptions.push_back(node->create_subscription<T>("/probe/in/"+name,10,callback));
#else
  auto pub=s10_ros::Advertise<T>(node,"/probe/out/"+name,10);
  subscriptions.push_back(s10_ros::Subscribe<T>(node,"/probe/in/"+name,10,callback,
    (name=="joints" || name=="imu") ? s10_ros::SensorReliability() : s10_ros::Reliability::Reliable));
#endif
  flush.push_back([queue,pub]() {for (auto &m:*queue) pub->publish(*m);queue->clear();});
}
int main() {
  s10_ros::Init();
  std::signal(SIGUSR1, [](int){stop_requested=1;});
  auto node=s10_ros::CreateNode("s10_transport_validation");
  Echo<drdds::msg::JointsData>(node,"joints");
  Echo<drdds::msg::JointsDataCmd>(node,"command");
  Echo<drdds::msg::ImuData>(node,"imu");
  Echo<drdds::msg::BatteryData>(node,"battery");
  Echo<drdds::msg::Steer>(node,"steer");
  Echo<std_msgs::msg::String>(node,"key");
  while (s10_ros::Ok() && !stop_requested) {
    for(auto &fn:flush)fn();
    s10_ros::SpinSome(node);
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  flush.clear();subscriptions.clear();node.reset();
  s10_ros::Shutdown();
}
