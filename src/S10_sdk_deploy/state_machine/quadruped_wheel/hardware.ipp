#pragma once
#include "hardware/s10_interface.hpp"

S10_FACTORY std::shared_ptr<RobotInterface> qw::MakeS10() {
    return std::make_shared<S10Interface>("S10");
}
