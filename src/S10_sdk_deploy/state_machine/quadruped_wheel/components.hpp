#pragma once

#include <memory>
#include "custom_types.h"

namespace rclcpp { class Node; }
namespace interface {
class RobotInterface;
class UserCommandInterface;
}
class StateBase;
struct ControllerData;

class UdpServer;

namespace qw {
using interface::RobotInterface;
using interface::UserCommandInterface;
using types::RobotName;
// Keep device and inference implementations out of the state graph.
std::shared_ptr<RobotInterface> MakeS10();
std::shared_ptr<UserCommandInterface> MakeKeyboard(RobotName name);
std::shared_ptr<UserCommandInterface> MakeGamepad(
    RobotName name, std::shared_ptr<UdpServer>& server);
std::shared_ptr<UserCommandInterface> MakeDdsInput(RobotName name);
void ConnectDdsInput(const std::shared_ptr<UserCommandInterface>& input,
                     const std::shared_ptr<rclcpp::Node>& node);
std::shared_ptr<StateBase> MakeRlController(
    RobotName name, const std::shared_ptr<ControllerData>& data);
}  // namespace qw
