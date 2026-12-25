#include "command_sources.h"
#include "keyboard_interface.hpp"
#include "dds_command_interface.hpp"

namespace interface {
std::shared_ptr<UserCommandInterface> MakeKeyboard(RobotName robot) {
    return std::make_shared<KeyboardInterface>(robot);
}

std::shared_ptr<UserCommandInterface> MakeDdsCommand(RobotName robot, const s10::NodePtr& node) {
    auto command = std::make_shared<DdsCommandInterface>(robot);
    command->SetNode(node);
    return command;
}
}
