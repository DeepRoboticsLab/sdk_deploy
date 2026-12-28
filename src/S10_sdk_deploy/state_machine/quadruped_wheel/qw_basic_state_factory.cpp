#include "qw_state_factory.hpp"
#include "joint_damping_state.hpp"
#include "standup_state.hpp"
#include "liedown_state.hpp"

namespace qw::detail {
std::shared_ptr<StateBase> make_standup(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data) { return std::make_shared<StandUpState>(name, state, data); }
std::shared_ptr<StateBase> make_liedown(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data) { return std::make_shared<LieDownState>(name, state, data); }
std::shared_ptr<StateBase> make_damping(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data) { return std::make_shared<JointDampingState>(name, state, data); }
}  // namespace qw::detail
