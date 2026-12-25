#include "command_sources.h"
#include "udp_server.hpp"

namespace interface {
std::shared_ptr<UserCommandInterface> MakeGamepad(RobotName robot, MotionStateFeedback* feedback,
                                                  std::shared_ptr<UdpServer>& server) {
    auto command = std::make_shared<GamepadInterface>(robot);
    command->SetMotionStateFeedback(feedback);
    server = std::make_shared<UdpServer>(command);
    return command;
}
}
