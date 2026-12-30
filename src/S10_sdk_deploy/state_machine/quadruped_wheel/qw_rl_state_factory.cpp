#include <filesystem>
#include <array>
#include "qw_state_factory.hpp"
#include "rl_control_state.hpp"

namespace qw::detail {
std::shared_ptr<StateBase> make_rl(const RobotName& name, const std::string& state, const std::shared_ptr<ControllerData>& data) { return std::make_shared<RLControlState>(name, state, data); }
}  // namespace qw::detail
