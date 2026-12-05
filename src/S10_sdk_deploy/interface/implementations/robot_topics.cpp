#include "robot_topics.h"

// ROS message allocation/copy adapters compile without the robot's Eigen math.
namespace robot_topics {
Handles Connect(const s10_ros::Node &node, void *receiver,
    void (*joints)(void *, const drdds::msg::JointsData::SharedPtr),
    void (*imu)(void *, const drdds::msg::ImuData::SharedPtr),
    void (*battery)(void *, const drdds::msg::BatteryData::SharedPtr)) {
  Handles result;
  result.commands = s10_ros::Advertise<drdds::msg::JointsDataCmd>(node, "/JOINTS_CMD", 10);
  result.joints = s10_ros::Subscribe<drdds::msg::JointsData>(node, "/JOINTS_DATA", 10,
      [=](drdds::msg::JointsData::SharedPtr msg) { joints(receiver, std::move(msg)); },
      s10_ros::SensorReliability());
  result.imu = s10_ros::Subscribe<drdds::msg::ImuData>(node, "/IMU_DATA", 10,
      [=](drdds::msg::ImuData::SharedPtr msg) { imu(receiver, std::move(msg)); },
      s10_ros::SensorReliability());
  result.battery = s10_ros::Subscribe<drdds::msg::BatteryData>(node, "/BATTERY_DATA", 10,
      [=](drdds::msg::BatteryData::SharedPtr msg) { battery(receiver, std::move(msg)); });
  return result;
}
}
