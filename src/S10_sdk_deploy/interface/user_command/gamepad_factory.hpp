#pragma once

#include "user_command_interface.h"
#include <memory>

namespace interface {
struct GamepadSession {
    std::shared_ptr<UserCommandInterface> cmd;
    std::shared_ptr<void> server;
};
GamepadSession CreateGamepadSession(types::RobotName robot_name);
}  // namespace interface
