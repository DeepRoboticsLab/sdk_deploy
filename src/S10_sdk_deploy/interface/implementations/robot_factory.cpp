#include "interface_factory.h"
#include "robot_interface.h"
#include "basic_function.hpp"
using namespace interface;
#include "hardware/s10_interface.hpp"

std::shared_ptr<RobotInterface> CreateS10RobotInterface() {
    return std::make_shared<S10Interface>("S10");
}
