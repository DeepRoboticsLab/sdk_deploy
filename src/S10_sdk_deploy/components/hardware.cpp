#include "factories.h"
#include "hardware_utils.h"
#include "robot_interface.h"
using namespace interface;
#include "hardware/s10_interface.hpp"

std::shared_ptr<RobotInterface> qw::make_hardware() {
    return std::make_shared<S10Interface>("S10");
}
