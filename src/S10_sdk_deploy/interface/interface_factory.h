#pragma once
#include "custom_types.h"
#include <memory>

namespace interface { class UserCommandInterface; class RobotInterface; }
namespace rclcpp { class Node; }
class UdpServer;

struct GamepadInterfaces {
    std::shared_ptr<interface::UserCommandInterface> command;
    std::shared_ptr<UdpServer> transport;
};

std::shared_ptr<interface::UserCommandInterface> CreateKeyboardInterface(types::RobotName name);
GamepadInterfaces CreateGamepadInterface(types::RobotName name);
std::shared_ptr<interface::UserCommandInterface> CreateDdsCommandInterface(types::RobotName name);
void SetDdsCommandNode(const std::shared_ptr<interface::UserCommandInterface>& command,
                       const std::shared_ptr<rclcpp::Node>& node);
std::shared_ptr<interface::RobotInterface> CreateS10RobotInterface();
