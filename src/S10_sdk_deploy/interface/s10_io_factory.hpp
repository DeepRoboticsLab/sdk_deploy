#pragma once

#include "robot_interface.h"
#include "user_command_interface.h"
#include <memory>
#include <string>

namespace interface {
std::shared_ptr<RobotInterface> CreateS10Interface(const std::string& robot_name);
std::shared_ptr<UserCommandInterface> CreateDdsCommandInterface(types::RobotName robot_name,
                                                                const rcl_lite::Node::SharedPtr& node);
std::shared_ptr<UserCommandInterface> CreateKeyboardInterface(types::RobotName robot_name);
}  // namespace interface
