#include "common_types.h"
#include "custom_types.h"
using namespace types;
#include "s10_io_factory.hpp"
using namespace interface;
#include "basic_function.hpp"
#include "hardware/s10_interface.hpp"

namespace interface {
std::shared_ptr<RobotInterface> CreateS10Interface(const std::string& robot_name) {
    return std::make_shared<::S10Interface>(robot_name);
}
}  // namespace interface
