#pragma once
#include "keyboard_interface.hpp"

S10_FACTORY std::shared_ptr<UserCommandInterface> qw::MakeKeyboard(RobotName name) {
    return std::make_shared<KeyboardInterface>(name);
}
