#include "components.hpp"
#include "keyboard_interface.hpp"

std::shared_ptr<UserCommandInterface> qw::MakeKeyboard(RobotName name) {
    return std::make_shared<KeyboardInterface>(name);
}
