#include "components.hpp"
#include "user_command_interface.h"
#include "udp_server.hpp"

std::shared_ptr<UserCommandInterface> qw::MakeGamepad(
    RobotName name, std::shared_ptr<UdpServer>& server) {
    auto input = std::make_shared<GamepadInterface>(name);
    server = std::make_shared<UdpServer>(input.get());
    return input;
}
