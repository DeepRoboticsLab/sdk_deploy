#include "s10_interface.hpp"

std::shared_ptr<interface::RobotInterface> interface::MakeS10Interface() {
    return std::make_shared<S10Interface>("S10");
}
