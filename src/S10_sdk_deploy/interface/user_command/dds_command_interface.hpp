#pragma once

#include "user_command_interface.h"
#include <memory>

namespace rclcpp {
class Node;
}

using namespace interface;
using namespace types;

class DdsCommandInterface : public UserCommandInterface {
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

public:
    explicit DdsCommandInterface(RobotName robot_name);
    ~DdsCommandInterface() override;

    void SetNode(std::shared_ptr<rclcpp::Node> node);
    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
};
