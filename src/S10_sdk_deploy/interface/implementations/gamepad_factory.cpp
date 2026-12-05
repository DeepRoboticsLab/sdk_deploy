#include "interface_factory.h"
#include "user_command_interface.h"
using namespace interface;
#include "gamepad_interface.hpp"
#include "udp_server.hpp"

GamepadInterfaces CreateGamepadInterface(types::RobotName name) {
    auto command = std::shared_ptr<GamepadInterface>(new GamepadInterface(name));
    return {command, std::shared_ptr<UdpServer>(new UdpServer(command))};
}
