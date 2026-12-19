#include "s10_interfaces.hpp"
#include "hardware/s10_interface.hpp"

interface::RobotInterface::RobotInterface(const std::string& robot_name, int dof_num)
    : robot_name_(robot_name), dof_num_(dof_num) {
    start_flag_ = true;
    joint_cmd_ = Eigen::Matrix<float, Eigen::Dynamic, 5>::Zero(dof_num_, 5);
    node_ = transport::open();
}

namespace interface {
void spin_robot(RobotInterface& robot) {
    transport::spin(robot.get_node());
}
}

std::shared_ptr<interface::RobotInterface> qw::make_robot() {
    return std::make_shared<S10Interface>("S10");
}
