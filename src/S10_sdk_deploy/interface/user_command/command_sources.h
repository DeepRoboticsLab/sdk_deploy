#pragma once

#include "user_command_interface.h"
#include "ros_node.h"

class UdpServer;
namespace interface {
std::shared_ptr<UserCommandInterface> MakeGamepad(RobotName robot, MotionStateFeedback* feedback,
                                                  std::shared_ptr<UdpServer>& server);
std::shared_ptr<UserCommandInterface> MakeKeyboard(RobotName robot);
std::shared_ptr<UserCommandInterface> MakeDdsCommand(RobotName robot, const s10::NodePtr& node);
}
