/**
 * @file qw_states_rl.cpp
 * @brief Parallel TU for StandUpState, RLControlState, and LieDownState factories.
 */
#include "quadruped_wheel/standup_state.hpp"
#include "quadruped_wheel/rl_control_state.hpp"
#include "quadruped_wheel/liedown_state.hpp"

namespace qw {

std::shared_ptr<StateBase> MakeStandUpState(
    RobotName robot_name, const std::string& name, std::shared_ptr<ControllerData> data_ptr) {
    return std::make_shared<StandUpState>(robot_name, name, std::move(data_ptr));
}

std::shared_ptr<StateBase> MakeRLControlState(
    RobotName robot_name, const std::string& name, std::shared_ptr<ControllerData> data_ptr) {
    return std::make_shared<RLControlState>(robot_name, name, std::move(data_ptr));
}

std::shared_ptr<StateBase> MakeLieDownState(
    RobotName robot_name, const std::string& name, std::shared_ptr<ControllerData> data_ptr) {
    return std::make_shared<LieDownState>(robot_name, name, std::move(data_ptr));
}

}  // namespace qw
