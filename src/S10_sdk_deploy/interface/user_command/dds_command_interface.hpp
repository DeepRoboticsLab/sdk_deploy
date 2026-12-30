#pragma once

#include "user_command_interface.h"
#include <memory>

namespace s10_ros2 {
class HardwareTransport;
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

    void SetTransport(s10_ros2::HardwareTransport* transport);
    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
};
