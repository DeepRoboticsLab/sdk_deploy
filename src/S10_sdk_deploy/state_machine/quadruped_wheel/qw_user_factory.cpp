#include "qw_state_factory.hpp"
#include "keyboard_interface.hpp"
#include "dds_command_interface.hpp"

#ifdef S10_BUILD_INTERNAL_LIGHT_QW_HEADER
uint8_t GamepadMotionState(MotionStateFeedback* feedback) {
    return feedback->GetCurrentState();
}
#endif

namespace qw::detail {
std::shared_ptr<UserCommandInterface> make_keyboard(RobotName name) { return std::make_shared<KeyboardInterface>(name); }
void share_node(const std::shared_ptr<UserCommandInterface>& cmd, const std::shared_ptr<RobotInterface>& robot) {
    auto dds = std::dynamic_pointer_cast<DdsCommandInterface>(cmd);
    if (dds) dds->SetNode(robot->get_node());
}
std::shared_ptr<UserCommandInterface> make_dds(RobotName name) { return std::make_shared<DdsCommandInterface>(name); }
}  // namespace qw::detail
