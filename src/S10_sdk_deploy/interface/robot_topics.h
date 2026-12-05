#pragma once
#include "ros_transport.h"
#include "drdds/msg/detail/joints_data__struct.hpp"
#include "drdds/msg/detail/joints_data_cmd__struct.hpp"
#include "drdds/msg/detail/imu_data__struct.hpp"
#include "drdds/msg/detail/battery_data__struct.hpp"

namespace robot_topics {
struct Handles {
  std::shared_ptr<s10_ros::Publisher<drdds::msg::JointsDataCmd>> commands;
  s10_ros::Subscription joints, imu, battery;
};
Handles Connect(const s10_ros::Node &node, void *receiver,
    void (*joints)(void *, const drdds::msg::JointsData::SharedPtr),
    void (*imu)(void *, const drdds::msg::ImuData::SharedPtr),
    void (*battery)(void *, const drdds::msg::BatteryData::SharedPtr));
}
