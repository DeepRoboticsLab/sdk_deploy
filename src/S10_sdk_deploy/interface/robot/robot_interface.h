#pragma once

#include "common_types.h"
#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace rclcpp {
class Node;
}
namespace s10_ros2 {
class HardwareTransport;
}

using namespace types;

namespace interface {
const int BATTERY_DATA_SIZE = 8;

class RobotInterface {
public:
    RobotInterface(const std::string& robot_name, int dof_num);
    virtual ~RobotInterface();

    std::string robot_name_;
    const int dof_num_;
    Eigen::Matrix<float, Eigen::Dynamic, 5> joint_cmd_;
    std::atomic<bool> start_flag_;
    std::shared_ptr<s10_ros2::HardwareTransport> transport_;
    std::shared_ptr<rclcpp::Node> node_;

    std::shared_ptr<rclcpp::Node> get_node() {
        return node_;
    }

    s10_ros2::HardwareTransport* get_transport() {
        return transport_.get();
    }

    virtual void Start() = 0;
    virtual void Stop() = 0;
    virtual double GetInterfaceTimeStamp() = 0;
    virtual VecXf GetJointPosition() = 0;
    virtual VecXf GetJointVelocity() = 0;
    virtual VecXf GetJointTorque() = 0;
    virtual Vec3f GetImuRpy() = 0;
    virtual Vec3f GetImuAcc() = 0;
    virtual Vec3f GetImuOmega() = 0;
    virtual void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) = 0;

    virtual MatXf GetJointCommand() {
        return joint_cmd_;
    }

    virtual VecXf GetContactForce() = 0;

    virtual VecXf GetMotorTemperture() {
        return 30.f * VecXf::Ones(dof_num_);
    }

    virtual VecXf GetDriverTemperture() {
        return VecXf::Zero(dof_num_);
    }

    virtual std::vector<uint16_t> GetBatteryData() {
        return std::vector<uint16_t>(BATTERY_DATA_SIZE, 0);
    }

    virtual double GetImuTimestamp() {
        return 0.;
    }

    virtual std::vector<uint16_t> GetDriverStatusWord() {
        return std::vector<uint16_t>(dof_num_, 1);
    }

    virtual std::vector<uint16_t> GetJointDataID() {
        return std::vector<uint16_t>(dof_num_, 0);
    }

    virtual void RefreshRobotData() {}
};

}  // namespace interface
