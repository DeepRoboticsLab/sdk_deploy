#include "components.hpp"
#include "hardware/s10_interface.hpp"

std::shared_ptr<RobotInterface> qw::MakeS10() {
    return std::make_shared<S10Interface>("S10");
}
