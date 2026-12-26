#include "common_types.h"
using namespace types;
#include "user_command_interface.h"
using namespace interface;
#include "udp_server.hpp"

std::shared_ptr<UserCommandInterface> makeGamepad(RobotName robot, std::shared_ptr<UdpServer>& server) {
    auto pad = std::make_shared<GamepadInterface>(robot);
    server = std::make_shared<UdpServer>(pad.get());
    return pad;
}
