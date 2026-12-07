#include "common_types.h"
#include "custom_types.h"
using namespace types;
#include "s10_io_factory.hpp"
#include "keyboard_interface.hpp"

namespace interface {
std::shared_ptr<UserCommandInterface> CreateKeyboardInterface(types::RobotName robot_name) {
    return std::make_shared<::KeyboardInterface>(robot_name);
}
}  // namespace interface
