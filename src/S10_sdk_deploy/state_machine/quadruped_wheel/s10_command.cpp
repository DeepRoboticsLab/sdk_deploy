#include "s10_interfaces.hpp"
#include "dds_command_interface.hpp"

std::shared_ptr<interface::UserCommandInterface> qw::make_dds_command(types::RobotName name) {
    return std::make_shared<DdsCommandInterface>(name);
}

void qw::attach_dds_node(const std::shared_ptr<interface::UserCommandInterface>& command,
                         interface::RobotInterface& robot) {
    if (auto dds = std::dynamic_pointer_cast<DdsCommandInterface>(command)) {
        dds->SetNode(robot.get_node());
    }
}
