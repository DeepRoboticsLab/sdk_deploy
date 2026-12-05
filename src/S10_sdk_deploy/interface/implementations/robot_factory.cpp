#include "interface_factory.h"
#include "robot_interface.h"
#include "scalar_functions.hpp"
using namespace interface;
#include "hardware/s10_interface.hpp"

std::shared_ptr<RobotInterface> CreateS10RobotInterface() {
    return std::shared_ptr<RobotInterface>(new S10Interface("S10"));
}
