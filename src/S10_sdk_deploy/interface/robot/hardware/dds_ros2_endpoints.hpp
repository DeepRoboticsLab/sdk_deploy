#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace rclcpp {
class Node;
class SubscriptionBase;
}  // namespace rclcpp

namespace s10_ros2 {

struct JointsDataSample {
    int count = 0;
    float position[32]{};
    float velocity[32]{};
    float torque[32]{};
    float motion_temp[32]{};
    float driver_temp[32]{};
    uint16_t status_word[32]{};
    double stamp_sec = 0.0;
};

struct ImuDataSample {
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
    float acc_x = 0.0f;
    float acc_y = 0.0f;
    float acc_z = 0.0f;
    float omega_x = 0.0f;
    float omega_y = 0.0f;
    float omega_z = 0.0f;
    double stamp_sec = 0.0;
};

struct BatteryDataSample {
    uint8_t battery_level = 0;
};

struct SteerSample {
    float x = 0.0f;
    float y = 0.0f;
    float yaw = 0.0f;
};

struct JointCmdItem {
    float position = 0.0f;
    float velocity = 0.0f;
    float torque = 0.0f;
    float kp = 0.0f;
    float kd = 0.0f;
    uint16_t control_word = 0;
};

struct JointsCmdPublisherHandle;

std::shared_ptr<rclcpp::Node> CreateNode(const std::string& name);
void SpinNode(const std::shared_ptr<rclcpp::Node>& node);
void SpinSomeNode(const std::shared_ptr<rclcpp::Node>& node);
bool IsRosOk();

std::shared_ptr<JointsCmdPublisherHandle> CreateJointsCmdPublisher(
    const std::shared_ptr<rclcpp::Node>& node);
void PublishJointsCmd(
    const std::shared_ptr<JointsCmdPublisherHandle>& handle,
    const JointCmdItem* items,
    int dof_num);

std::shared_ptr<rclcpp::SubscriptionBase> CreateJointsDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    int dof_num,
    std::function<void(const JointsDataSample&)> cb);

std::shared_ptr<rclcpp::SubscriptionBase> CreateImuDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const ImuDataSample&)> cb);

std::shared_ptr<rclcpp::SubscriptionBase> CreateBatteryDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const BatteryDataSample&)> cb);

std::shared_ptr<rclcpp::SubscriptionBase> CreateSteerSubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const SteerSample&)> cb);

std::shared_ptr<rclcpp::SubscriptionBase> CreateKeySubscription(
    const std::shared_ptr<rclcpp::Node>& node,
    std::function<void(const std::string&)> cb);

}  // namespace s10_ros2
