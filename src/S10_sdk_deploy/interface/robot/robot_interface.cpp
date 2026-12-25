#include "robot_interface.h"
#include <rclcpp/node.hpp>

namespace interface {
RobotInterface::RobotInterface(const std::string& robot_name, int dof_num)
    : robot_name_(robot_name), dof_num_(dof_num) {
    start_flag_ = true;
    joint_cmd_ = Eigen::Matrix<float, Eigen::Dynamic, 5>::Zero(dof_num_, 5);
    node_ = std::make_shared<rclcpp::Node>("rl_deploy");
}
RobotInterface::~RobotInterface() = default;
}  // namespace interface
