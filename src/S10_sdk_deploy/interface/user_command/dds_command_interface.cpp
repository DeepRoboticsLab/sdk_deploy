#include "dds_command_interface.hpp"
#include "hardware/dds_node_bridge.hpp"

#include <chrono>
#include <cstring>
#include <iostream>

struct DdsCommandInterface::Impl {
    std::shared_ptr<rclcpp::Node> node_;
    dds_bridge::CommandTransport transport_;
};

// 静态按键查表（G20 + G12 兼容映射，避免拉入 <unordered_map>）
bool DdsCommandInterface::LookupKeyCode(const std::string& key, KeyCode& out) {
    struct Entry {
        const char* name;
        KeyCode code;
    };
    static constexpr Entry kKeyTable[] = {
        {"G20_KEY_L1", KeyCode::L1},
        {"G20_KEY_L2", KeyCode::L2},
        {"G20_KEY_R1", KeyCode::R1},
        {"G20_KEY_R2", KeyCode::R2},
        {"G12_KEY_C", KeyCode::L1},
        {"G12_KEY_A", KeyCode::L2},
        {"G12_KEY_B", KeyCode::R1},
        {"G12_KEY_D", KeyCode::R2},
    };
    for (const auto& entry : kKeyTable) {
        if (key == entry.name) {
            out = entry.code;
            return true;
        }
    }
    return false;
}

DdsCommandInterface::DdsCommandInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), impl_(std::make_unique<Impl>()) {
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

DdsCommandInterface::~DdsCommandInterface() {
    Stop();
}

void DdsCommandInterface::SetNode(std::shared_ptr<rclcpp::Node> node) {
    impl_->node_ = std::move(node);
}

void DdsCommandInterface::Start() {
    if (!impl_->node_) {
        std::cerr << "[DDS] Error: node not set! Call SetNode() first." << std::endl;
        return;
    }

    impl_->transport_.Start(
        impl_->node_,
        [this](const dds_bridge::SteerSample& msg) {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            usr_cmd_->forward_vel_scale = msg.x;
            usr_cmd_->side_vel_scale = msg.y;
            usr_cmd_->turnning_vel_scale = msg.yaw;

            static auto last_print = std::chrono::steady_clock::now();
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration<double>(now - last_print).count() >= 0.5) {
                last_print = now;
                std::cout << "[DDS] Steer X=" << usr_cmd_->forward_vel_scale
                          << " Y=" << usr_cmd_->side_vel_scale
                          << " Yaw=" << usr_cmd_->turnning_vel_scale << std::endl;
            }
        },
        [this](const std::string& keyStr) {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            std::cout << "[DDS] Key: " << keyStr << std::endl;

            KeyCode code = KeyCode::L1;
            if (LookupKeyCode(keyStr, code)) {
                switch (code) {
                    case KeyCode::L1:
                        if (GetCurrentMotionState() == RobotMotionState::WaitingForStand
                            || GetCurrentMotionState() == RobotMotionState::LieDown) {
                            usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                            std::cout << "[DDS][MODE] Standing Up" << std::endl;
                        }
                        break;
                    case KeyCode::L2:
                        if (GetCurrentMotionState() == RobotMotionState::StandingUp) {
                            usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                            std::cout << "[DDS][MODE] RL Control" << std::endl;
                        }
                        break;
                    case KeyCode::R1:
                        if (GetCurrentMotionState() == RobotMotionState::StandingUp
                            || GetCurrentMotionState() == RobotMotionState::RLControlMode) {
                            usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                            std::cout << "[DDS][MODE] Lie Down" << std::endl;
                        }
                        break;
                    case KeyCode::R2:
                        usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                        std::cout << "[DDS][MODE] Joint Damping" << std::endl;
                        break;
                    default:
                        break;
                }
            }
        });

    std::cout << "\n╔════════════════════════════════════════════════╗\n"
              << "║              DDS COMMAND INTERFACE              ║\n"
              << "╚════════════════════════════════════════════════╝\n"
              << "  Topics:\n"
              << "    /STEER      → x=Forward, y=Side, yaw=Yaw\n"
              << "    /GAMEPAD_KEY → key name string\n"
              << "  Keys: L1=Stand  L2=RL Ctrl  R1=Lie Down  R2=Damping\n"
              << "\n";
}

void DdsCommandInterface::Stop() {
    impl_->transport_.Stop();
    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* DdsCommandInterface::GetUserCommand() {
    return usr_cmd_;
}
