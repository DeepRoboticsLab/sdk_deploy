// Only used in the loopback-only, disposable test workspace.
#include "quadruped_wheel/s10_interfaces.hpp"
#include "subscribe.hpp"
#include <rclcpp/utilities.hpp>
#include <chrono>

int main() {
    rclcpp::init(0, nullptr);
    auto robot = qw::make_robot();
    auto controls = qw::make_dds_command(types::RobotName::S10);
    qw::attach_dds_node(controls, *robot);
    controls->Start();
    const auto start = std::chrono::steady_clock::now();
    bool received = false;
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
        transport::spin_some(robot->get_node());
        const auto* cmd = controls->GetUserCommand();
        if (robot->GetBatteryData().at(0) == 67 && cmd->forward_vel_scale == 0.25f &&
                cmd->side_vel_scale == -0.125f && cmd->turnning_vel_scale == 0.5f) {
            received = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    controls->Stop();
    const auto* cmd = controls->GetUserCommand();
    bool cleared = cmd->forward_vel_scale == 0 && cmd->side_vel_scale == 0 &&
                   cmd->turnning_vel_scale == 0;
    controls.reset();
    robot.reset();
    rclcpp::shutdown();
    if (!received || !cleared) return 1;
    std::cout << "PASS DDS steering axes, battery level and steering reset on stop\n";
}
