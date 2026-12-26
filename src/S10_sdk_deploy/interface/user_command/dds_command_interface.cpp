#include "dds_command_interface.hpp"
#include "hardware/ros2_transport.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

struct DdsCommandInterface::Impl {
    s10_ros2::HardwareTransport* transport = nullptr;
    std::mutex cmd_mutex;

    static KeyCode LookupKey(const std::string& key) {
        if (key == "G20_KEY_L1" || key == "G12_KEY_C") return KeyCode::L1;
        if (key == "G20_KEY_L2" || key == "G12_KEY_A") return KeyCode::L2;
        if (key == "G20_KEY_R1" || key == "G12_KEY_B") return KeyCode::R1;
        if (key == "G20_KEY_R2" || key == "G12_KEY_D") return KeyCode::R2;
        return KeyCode::UNKNOWN;
    }
};

DdsCommandInterface::DdsCommandInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), impl_(std::make_unique<Impl>()) {
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

DdsCommandInterface::~DdsCommandInterface() {
    Stop();
}

void DdsCommandInterface::SetTransport(s10_ros2::HardwareTransport* transport) {
    impl_->transport = transport;
}

void DdsCommandInterface::Start() {
    if (!impl_->transport) {
        std::fprintf(stderr, "[DDS] Error: transport not set! Call SetTransport() first.\n");
        return;
    }

    auto handle_steer = [this](float x, float y, float yaw) {
        std::lock_guard<std::mutex> lock(impl_->cmd_mutex);
        usr_cmd_->forward_vel_scale = x;
        usr_cmd_->side_vel_scale = y;
        usr_cmd_->turnning_vel_scale = yaw;

        static auto last_print = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - last_print).count() >= 0.5) {
            last_print = now;
            std::printf("[DDS] Steer X=%g Y=%g Yaw=%g\n",
                        usr_cmd_->forward_vel_scale,
                        usr_cmd_->side_vel_scale,
                        usr_cmd_->turnning_vel_scale);
        }
    };

    auto handle_key = [this](const std::string& keyStr) {
        std::lock_guard<std::mutex> lock(impl_->cmd_mutex);
        std::printf("[DDS] Key: %s\n", keyStr.c_str());

        switch (Impl::LookupKey(keyStr)) {
            case KeyCode::L1:
                if (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand ||
                    msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                    std::puts("[DDS][MODE] Standing Up");
                }
                break;
            case KeyCode::L2:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                    std::puts("[DDS][MODE] RL Control");
                }
                break;
            case KeyCode::R1:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp ||
                    msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                    std::puts("[DDS][MODE] Lie Down");
                }
                break;
            case KeyCode::R2:
                usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                std::puts("[DDS][MODE] Joint Damping");
                break;
            default:
                break;
        }
    };

    impl_->transport->StartCommandTopics(std::move(handle_steer), std::move(handle_key));

    std::puts("\n╔════════════════════════════════════════════════╗\n"
              "║              DDS COMMAND INTERFACE              ║\n"
              "╚════════════════════════════════════════════════╝\n"
              "  Topics:\n"
              "    /STEER      → x=Forward, y=Side, yaw=Yaw\n"
              "    /GAMEPAD_KEY → key name string\n"
              "  Keys: L1=Stand  L2=RL Ctrl  R1=Lie Down  R2=Damping\n");
}

void DdsCommandInterface::Stop() {
    if (impl_ && impl_->transport) {
        impl_->transport->StopCommandTopics();
    }
    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* DdsCommandInterface::GetUserCommand() {
    return usr_cmd_;
}
