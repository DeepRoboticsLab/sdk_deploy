#include "interface_factory.h"
#include "user_command_interface.h"
using namespace interface;
#include "keyboard_interface.hpp"

std::shared_ptr<UserCommandInterface> CreateKeyboardInterface(types::RobotName name) {
    return std::shared_ptr<UserCommandInterface>(new KeyboardInterface(name));
}
