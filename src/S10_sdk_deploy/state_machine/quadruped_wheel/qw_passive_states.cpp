#include "qw_state_factory.hpp"
#include "idle_state.hpp"

namespace qw::detail {
std::shared_ptr<StateBase> make_idle(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data) { return std::make_shared<IdleState>(name, state, data); }
}  // namespace qw::detail
