#pragma once

#include "state_base.h"

namespace qw {
// Keep the four conventional controllers independent of the RL runner.
struct PostureStates {
    PostureStates(RobotName robot, const std::shared_ptr<ControllerData>& data);
    std::shared_ptr<StateBase> idle, standup, joint_damping, liedown;
};
}
