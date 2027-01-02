#include "factories.h"
#include "user_command_base.h"

extern template uint8_t interface::ReadMotionState(MotionStateFeedback*);

using namespace types;
using namespace interface;
#include "udp_server.hpp"

std::shared_ptr<UserCommandInterface> qw::make_gamepad(
    RobotName robot, std::shared_ptr<UdpServer>& server) {
    auto gamepad = std::make_shared<GamepadInterface>(robot);
    server = std::make_shared<UdpServer>(gamepad.get());
    return gamepad;
}
