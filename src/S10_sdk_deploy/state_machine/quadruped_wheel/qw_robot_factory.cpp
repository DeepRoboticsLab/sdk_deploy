#include "qw_state_factory.hpp"
#include "hardware/s10_interface.hpp"

namespace qw::detail {
std::shared_ptr<RobotInterface> make_s10_interface(const std::string& name) { return std::make_shared<S10Interface>(name); }
}  // namespace qw::detail
