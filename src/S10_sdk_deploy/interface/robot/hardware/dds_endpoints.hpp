#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace rclcpp {
class Node;
}

namespace dds_endpoints {

struct JointCmdSample {
    float position, velocity, torque, kp, kd;
    uint16_t control_word;
};

struct JointStateSample {
    float position, velocity, torque, motion_temp, driver_temp;
    uint16_t status_word;
};

struct ImuSample {
    float roll, pitch, yaw;
    float acc_x, acc_y, acc_z;
    float omega_x, omega_y, omega_z;
    double stamp_sec;
};

struct EndpointHandle {
    virtual ~EndpointHandle() = default;
};

struct JointsCmdPublisher : EndpointHandle {
    virtual void Publish(const JointCmdSample* samples, int dof_num) = 0;
};

std::unique_ptr<JointsCmdPublisher> CreateJointsCmdPublisher(const std::shared_ptr<rclcpp::Node>& node);
std::unique_ptr<EndpointHandle> CreateJointsDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node, int dof_num,
    std::function<void(const JointStateSample*, int, double)> cb);
std::unique_ptr<EndpointHandle> CreateImuDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(const ImuSample&)> cb);
std::unique_ptr<EndpointHandle> CreateBatteryDataSubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(uint8_t)> cb);
std::unique_ptr<EndpointHandle> CreateSteerSubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(float, float, float)> cb);
std::unique_ptr<EndpointHandle> CreateKeySubscription(
    const std::shared_ptr<rclcpp::Node>& node, std::function<void(const std::string&)> cb);

}  // namespace dds_endpoints
