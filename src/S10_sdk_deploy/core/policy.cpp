#include <filesystem>
#include <functional>
#include <unordered_map>
#include "quadruped_wheel/rl_control_state.hpp"

std::shared_ptr<StateBase> makePolicy(types::RobotName robot, std::shared_ptr<ControllerData> data) {
    return std::make_shared<qw::RLControlState>(robot, "rl_control", data);
}
