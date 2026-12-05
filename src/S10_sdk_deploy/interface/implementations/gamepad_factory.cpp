#include "interface_factory.h"
#include "user_command_interface.h"
using namespace interface;
#include "gamepad_interface.hpp"
#include "udp_server.hpp"

GamepadInterfaces CreateGamepadInterface(types::RobotName name) {
    auto command = std::make_shared<GamepadInterface>(name);
    return {command, std::make_shared<UdpServer>(command.get())};
}
