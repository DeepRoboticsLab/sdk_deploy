#include "factories.h"
#include "dds_command_interface.hpp"

std::shared_ptr<UserCommandInterface> qw::make_dds_input(types::RobotName robot) {
    return std::make_shared<DdsCommandInterface>(robot);
}

void qw::share_node(const std::shared_ptr<UserCommandInterface>& input,
                    const std::shared_ptr<rclcpp::Node>& node) {
    if (auto dds = std::dynamic_pointer_cast<DdsCommandInterface>(input)) {
        dds->SetNode(node);
    }
}
