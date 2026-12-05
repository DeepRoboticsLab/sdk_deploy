#include "state_factories.h"
#include "standup_state.hpp"
#include "liedown_state.hpp"

namespace qw {
std::shared_ptr<StateBase> CreateStandUpState(types::RobotName name, std::shared_ptr<ControllerData> data) {
  return std::shared_ptr<StateBase>(new StandUpState(name, "standup_state", std::move(data)));
}
std::shared_ptr<StateBase> CreateLieDownState(types::RobotName name, std::shared_ptr<ControllerData> data) {
  return std::shared_ptr<StateBase>(new LieDownState(name, "liedown_state", std::move(data)));
}
}
