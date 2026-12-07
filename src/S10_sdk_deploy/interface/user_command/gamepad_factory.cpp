#include "common_types.h"
#include "custom_types.h"
using namespace types;
#include "gamepad_factory.hpp"
using namespace interface;
#include "gamepad_interface.hpp"
#include "udp_server.hpp"

namespace interface {
GamepadSession CreateGamepadSession(types::RobotName robot_name) {
    auto gp = std::make_shared<::GamepadInterface>(robot_name);
    auto srv = std::make_shared<::UdpServer>(gp.get());
    return GamepadSession{gp, srv};
}
}  // namespace interface
