#include "interface_factory.h"
#include "user_command_interface.h"
using namespace interface;
#include "dds_command_interface.hpp"

std::shared_ptr<UserCommandInterface> CreateDdsCommandInterface(types::RobotName name) {
    return std::shared_ptr<UserCommandInterface>(new DdsCommandInterface(name));
}

void SetDdsCommandNode(const std::shared_ptr<UserCommandInterface>& command,
                       const std::shared_ptr<rclcpp::Node>& node) {
    auto dds = std::dynamic_pointer_cast<DdsCommandInterface>(command);
    if (dds) dds->SetNode(node);
}
