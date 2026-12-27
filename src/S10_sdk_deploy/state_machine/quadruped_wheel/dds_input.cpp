#include "components.hpp"
#include "user_command_interface.h"
#include "dds_command_interface.hpp"

std::shared_ptr<UserCommandInterface> qw::MakeDdsInput(RobotName name) {
    return std::make_shared<DdsCommandInterface>(name);
}

void qw::ConnectDdsInput(const std::shared_ptr<UserCommandInterface>& input,
                         const std::shared_ptr<rclcpp::Node>& node) {
    if (auto dds_input = std::dynamic_pointer_cast<DdsCommandInterface>(input)) {
        dds_input->SetNode(node);
    }
}
