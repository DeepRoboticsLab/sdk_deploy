#include "s10_interfaces.hpp"
#include "udp_server.hpp"

std::shared_ptr<interface::UserCommandInterface> qw::make_gamepad(
    types::RobotName name, std::shared_ptr<UdpServer>& server) {
    auto gamepad = std::make_shared<GamepadInterface>(name);
    server = std::make_shared<UdpServer>(gamepad);
    return gamepad;
}
