/**
 * @file robot_interface.h
 * @brief this file is for applying robot's control interface
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */
#pragma once

#include "common_types.h"
#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace rclcpp {
class Node;
}

using namespace types;

namespace interface{
const int BATTERY_DATA_SIZE=8;

class RobotInterface{
private:
    /* data */
public:
    /**
     * @brief Construct a new Robot Interface object
     * @param  robot_name       robot name
     * @param  dof_num          The number of degrees of freedom of the robot.
     */
    RobotInterface(const std::string& robot_name, int dof_num);
    virtual ~RobotInterface();

    std::string robot_name_;
    const int dof_num_;
    Eigen::Matrix<float, Eigen::Dynamic, 5> joint_cmd_;
    std::atomic<bool> start_flag_;
    std::shared_ptr<rclcpp::Node> node_;

    std::shared_ptr<rclcpp::Node> get_node() {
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
    virtual void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) = 0;

    virtual MatXf GetJointCommand(){
        return joint_cmd_;
    }

    virtual VecXf GetContactForce() = 0;

    virtual VecXf GetMotorTemperture(){
        return 30.*VecXf::Ones(dof_num_);
    }

    virtual VecXf GetDriverTemperture(){
        return VecXf::Zero(dof_num_);
    }

    virtual std::vector<uint16_t> GetBatteryData(){
        return std::vector<uint16_t>(BATTERY_DATA_SIZE, 0);
    }

    virtual double GetImuTimestamp(){
        return 0.;
    }

    virtual std::vector<uint16_t> GetDriverStatusWord(){
        return std::vector<uint16_t>(dof_num_, 1);
    }

    virtual std::vector<uint16_t> GetJointDataID(){
        return std::vector<uint16_t>(dof_num_, 0);
    }

    virtual void RefreshRobotData(){
    }
};

};
