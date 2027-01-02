#pragma once

#include "custom_types.h"
#include "ros_runtime.h"

class UdpServer;
namespace interface {
class UserCommandInterface;
class RobotInterface;
}

namespace qw {
std::shared_ptr<interface::RobotInterface> make_hardware();
std::shared_ptr<interface::UserCommandInterface> make_dds_input(types::RobotName robot);
void share_node(const std::shared_ptr<interface::UserCommandInterface>& input,
                const std::shared_ptr<rclcpp::Node>& node);
std::shared_ptr<interface::UserCommandInterface> make_gamepad(
    types::RobotName robot, std::shared_ptr<UdpServer>& server);
}  // namespace qw
