#pragma once

#include "common_types.h"
#include "rcl_node_wrapper.hpp"
#include <atomic>
using namespace types;

namespace interface{
const int BATTERY_DATA_SIZE = 8;

class RobotInterface{
public:
    RobotInterface(const std::string& robot_name, int dof_num)
        : robot_name_(robot_name), dof_num_(dof_num) {
        start_flag_ = true;
        joint_cmd_ = MatXf::Zero(dof_num_, 5);
        node_ = std::make_shared<rcl_lite::Node>("rl_deploy");
    }
    virtual ~RobotInterface() {}

    std::string robot_name_;
    const int dof_num_;
    MatXf joint_cmd_;
    std::atomic<bool> start_flag_;
    rcl_lite::Node::SharedPtr node_;

    rcl_lite::Node::SharedPtr get_node() {
        return node_;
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
    virtual void SetJointCommand(MatXf input) = 0;

    virtual MatXf GetJointCommand() {
        return joint_cmd_;
    }
    virtual VecXf GetContactForce() = 0;
    virtual VecXf GetMotorTemperture() {
        return 30.0f * VecXf::Ones(dof_num_);
    }
    virtual VecXf GetDriverTemperture() {
        return VecXf::Zero(dof_num_);
    }
    virtual std::vector<uint16_t> GetBatteryData() {
        return std::vector<uint16_t>(BATTERY_DATA_SIZE, 0);
    }
    virtual double GetImuTimestamp() {
        return 0.0;
    }
    virtual std::vector<uint16_t> GetDriverStatusWord() {
        return std::vector<uint16_t>(dof_num_, 1);
    }
    virtual std::vector<uint16_t> GetJointDataID() {
        return std::vector<uint16_t>(dof_num_, 0);
    }
    virtual void RefreshRobotData() {}
};

};
