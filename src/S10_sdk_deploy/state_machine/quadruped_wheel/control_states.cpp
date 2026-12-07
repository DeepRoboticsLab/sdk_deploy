#include "state_factories.h"
#include "idle_state.hpp"
#include "joint_damping_state.hpp"
#include "rl_control_state.hpp"

namespace qw {
std::shared_ptr<StateBase> CreateIdleState(types::RobotName name, std::shared_ptr<ControllerData> data) {
  return std::shared_ptr<StateBase>(new IdleState(name, "idle_state", std::move(data)));
}
std::shared_ptr<StateBase> CreateRLControlState(types::RobotName name, std::shared_ptr<ControllerData> data) {
  return std::shared_ptr<StateBase>(new RLControlState(name, "rl_control", std::move(data)));
}
std::shared_ptr<StateBase> CreateJointDampingState(types::RobotName name, std::shared_ptr<ControllerData> data) {
  return std::shared_ptr<StateBase>(new JointDampingState(name, "joint_damping", std::move(data)));
}
}
