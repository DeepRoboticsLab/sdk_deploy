#include "posture_states.h"
#include "quadruped_wheel/idle_state.hpp"
#include "quadruped_wheel/standup_state.hpp"
#include "quadruped_wheel/joint_damping_state.hpp"
#include "quadruped_wheel/liedown_state.hpp"

qw::PostureStates::PostureStates(RobotName robot, const std::shared_ptr<ControllerData>& data_ptr) {
    idle = std::make_shared<IdleState>(robot, "idle_state", data_ptr);
    standup = std::make_shared<StandUpState>(robot, "standup_state", data_ptr);
    joint_damping = std::make_shared<JointDampingState>(robot, "joint_damping", data_ptr);
    liedown = std::make_shared<LieDownState>(robot, "liedown_state", data_ptr);
}
