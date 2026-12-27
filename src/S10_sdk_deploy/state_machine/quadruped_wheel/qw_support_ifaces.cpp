/**
 * @file qw_support_ifaces.cpp
 * @brief Balanced Eigen TU for SafeController, UdpServer, and KeyboardInterface.
 */
#include "common_types.h"
using namespace types;
#include "motion_state_feedback.hpp"
#include "basic_function.hpp"
#include "keyboard_interface.hpp"
#include "udp_server.hpp"
#include "safe_controller.hpp"

namespace qw {

std::shared_ptr<interface::UserCommandInterface> MakeKeyboardInterface(RobotName robot_name) {
    return std::make_shared<KeyboardInterface>(robot_name);
}

std::shared_ptr<UdpServer> MakeUdpServer(GamepadInterface* gp_ptr) {
    return std::make_shared<UdpServer>(gp_ptr);
}

std::shared_ptr<SafeController> MakeSafeController(
    RobotType robot_type,
    const std::string& path,
    std::shared_ptr<interface::RobotInterface> ri_ptr,
    std::shared_ptr<interface::UserCommandInterface> uc_ptr) {
    auto sc = std::make_shared<SafeController>(robot_type, path);
    sc->SetRobotDataSource(std::move(ri_ptr));
    sc->SetUserCommandDataSource(std::move(uc_ptr));
    return sc;
}

void StartSafeController(const std::shared_ptr<SafeController>& sc) {
    if (sc) sc->Start();
}

void StopSafeController(const std::shared_ptr<SafeController>& sc) {
    if (sc) sc->Stop();
}

}  // namespace qw
