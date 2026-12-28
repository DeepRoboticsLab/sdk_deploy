// The packet handlers only need command definitions and a feedback pointer.
#ifdef S10_BUILD_INTERNAL_LIGHT_QW_HEADER
#define S10_PACKET_UNIT
#endif
#include <climits>
#include <cstring>
#include <memory>
#include <mutex>
#include "common_types.h"
#ifndef S10_PACKET_UNIT
using types::Vec3f;
#endif
#include "user_command_interface.h"
using interface::UserCommandInterface;
#include "udp_server.hpp"

namespace qw::detail {
std::shared_ptr<interface::UserCommandInterface> make_gamepad(
        types::RobotName name, std::shared_ptr<UdpServer>& server) {
    auto gamepad = std::make_shared<GamepadInterface>(name);
    server = std::make_shared<UdpServer>(gamepad.get());
    return gamepad;
}
}  // namespace qw::detail
