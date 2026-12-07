#pragma once
#include <memory>
#include "custom_types.h"

class StateBase;
struct ControllerData;

namespace qw {
std::shared_ptr<StateBase> CreateIdleState(types::RobotName, std::shared_ptr<ControllerData>);
std::shared_ptr<StateBase> CreateStandUpState(types::RobotName, std::shared_ptr<ControllerData>);
std::shared_ptr<StateBase> CreateRLControlState(types::RobotName, std::shared_ptr<ControllerData>);
std::shared_ptr<StateBase> CreateJointDampingState(types::RobotName, std::shared_ptr<ControllerData>);
std::shared_ptr<StateBase> CreateLieDownState(types::RobotName, std::shared_ptr<ControllerData>);
}
