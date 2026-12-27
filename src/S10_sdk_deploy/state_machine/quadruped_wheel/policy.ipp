#pragma once
#include "rl_control_state.hpp"

S10_FACTORY std::shared_ptr<StateBase> qw::MakeRlController(
    RobotName name, const std::shared_ptr<ControllerData>& data) {
    return std::make_shared<RLControlState>(name, "rl_control", data);
}
