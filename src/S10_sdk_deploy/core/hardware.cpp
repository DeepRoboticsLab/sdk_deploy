#include "state_base.h"
#include "hardware/s10_interface.hpp"
std::shared_ptr<interface::RobotInterface> makeHardware() {
    return std::make_shared<S10Interface>("S10");
}
