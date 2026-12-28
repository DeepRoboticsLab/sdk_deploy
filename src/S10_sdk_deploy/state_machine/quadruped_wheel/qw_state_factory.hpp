#pragma once
#include "state_base.h"

class UdpServer;

namespace qw::detail {
std::shared_ptr<UserCommandInterface> make_keyboard(RobotName name);
std::shared_ptr<UserCommandInterface> make_gamepad(RobotName name, std::shared_ptr<UdpServer>& server);
void share_node(const std::shared_ptr<UserCommandInterface>& cmd, const std::shared_ptr<RobotInterface>& robot);
std::shared_ptr<UserCommandInterface> make_dds(RobotName name);
std::shared_ptr<RobotInterface> make_s10_interface(const std::string& name);
std::shared_ptr<StateBase> make_idle(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data);
std::shared_ptr<StateBase> make_standup(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data);
std::shared_ptr<StateBase> make_rl(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data);
std::shared_ptr<StateBase> make_damping(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data);
std::shared_ptr<StateBase> make_liedown(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data);
}  // namespace qw::detail
