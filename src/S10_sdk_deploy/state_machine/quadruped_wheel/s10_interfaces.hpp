#pragma once
#include "robot_interface.h"
#include "user_command_interface.h"

class UdpServer;

namespace qw {
// Keep the concrete DDS and gamepad implementations out of the state machine.
std::shared_ptr<interface::RobotInterface> make_robot();
std::shared_ptr<interface::UserCommandInterface> make_gamepad(
    types::RobotName name, std::shared_ptr<UdpServer>& server);
std::shared_ptr<interface::UserCommandInterface> make_dds_command(types::RobotName name);
void attach_dds_node(const std::shared_ptr<interface::UserCommandInterface>& command,
                     interface::RobotInterface& robot);
}  // namespace qw
