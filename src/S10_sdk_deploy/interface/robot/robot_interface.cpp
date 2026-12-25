#include "robot_interface.h"
#include "hardware/ros2_transport.hpp"

namespace interface {

RobotInterface::RobotInterface(const std::string& robot_name, int dof_num)
    : robot_name_(robot_name), dof_num_(dof_num) {
    start_flag_ = true;
    joint_cmd_ = Eigen::Matrix<float, Eigen::Dynamic, 5>::Zero(dof_num_, 5);
    transport_ = std::make_shared<s10_ros2::HardwareTransport>("rl_deploy");
    node_ = transport_->GetNode();
}

RobotInterface::~RobotInterface() = default;

}  // namespace interface
