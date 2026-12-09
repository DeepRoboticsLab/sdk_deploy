#include "dds_command_interface.hpp"

#include "drdds/msg/steer.h"
#include "std_msgs/msg/string.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

#include <chrono>
#include <cstdio>
#include <cstring>

struct drdds__msg__Steer;
struct std_msgs__msg__String;

namespace {
bool LookupKeyCode(const char* key, KeyCode& code) {
    static constexpr struct {
        const char* name;
        KeyCode code;
    } keys[] = {
        {"G20_KEY_L1", KeyCode::L1},
        {"G20_KEY_L2", KeyCode::L2},
        {"G20_KEY_R1", KeyCode::R1},
        {"G20_KEY_R2", KeyCode::R2},
        {"G12_KEY_C", KeyCode::L1},
        {"G12_KEY_A", KeyCode::L2},
        {"G12_KEY_B", KeyCode::R1},
        {"G12_KEY_D", KeyCode::R2}};
    for (const auto& entry : keys) {
        if (std::strcmp(key, entry.name) == 0) {
            code = entry.code;
            return true;
        }
    }
    return false;
}
}

DdsCommandInterface::DdsCommandInterface(RobotName robot_name)
    : interface::UserCommandInterface(robot_name) {
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

DdsCommandInterface::~DdsCommandInterface() {
    Stop();
}

void DdsCommandInterface::SteerCallback(const drdds__msg__Steer* msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    // 轴指令映射：参考 basic_server cmdHandle_Steer
    //   x → 前后(forward), y → 左右(side), yaw → 偏航(turnning)
    usr_cmd_->forward_vel_scale = msg->data.x;
    usr_cmd_->side_vel_scale = msg->data.y;
    usr_cmd_->turnning_vel_scale = msg->data.yaw;

    // 周期性打印轴指令（降频）
    static auto last_print = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_print).count() >= 0.5) {
        last_print = now;
        std::printf("[DDS] Steer X=%g Y=%g Yaw=%g\n", usr_cmd_->forward_vel_scale,
                    usr_cmd_->side_vel_scale, usr_cmd_->turnning_vel_scale);
        std::fflush(stdout);
    }
}

void DdsCommandInterface::KeyCallback(const std_msgs__msg__String* msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    const char* key = msg->data.data ? msg->data.data : "";
    std::printf("[DDS] Key: %s\n", key);
    std::fflush(stdout);

    KeyCode code;
    if (LookupKeyCode(key, code)) {
        switch (code) {
            case KeyCode::L1:
                if (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
                    || msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                    std::fputs("[DDS][MODE] Standing Up\n", stdout);
                    std::fflush(stdout);
                }
                break;
            case KeyCode::L2:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                    std::fputs("[DDS][MODE] RL Control\n", stdout);
                    std::fflush(stdout);
                }
                break;
            case KeyCode::R1:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp
                    || msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                    std::fputs("[DDS][MODE] Lie Down\n", stdout);
                    std::fflush(stdout);
                }
                break;
            case KeyCode::R2:
                usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                std::fputs("[DDS][MODE] Joint Damping\n", stdout);
                std::fflush(stdout);
                break;
            default:
                break;
        }
    }
}

void DdsCommandInterface::Start() {
    if (!node_) {
        std::fflush(stdout);
        std::fputs("[DDS] Error: node not set! Call SetNode() first.\n", stderr);
        std::fflush(stderr);
        return;
    }

    // 订阅 /STEER 话题（轴指令），参考 basic_server 发出端
    steer_sub_ = node_->CreateSubscription(
        "/STEER", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, Steer),
        [](const void* message, void* user_data) {
            static_cast<DdsCommandInterface*>(user_data)->SteerCallback(
                static_cast<const drdds__msg__Steer*>(message));
        }, this, sizeof(drdds__msg__Steer),
        [](void* m) -> bool { return drdds__msg__Steer__init(static_cast<drdds__msg__Steer*>(m)); },
        [](void* message) { drdds__msg__Steer__fini(static_cast<drdds__msg__Steer*>(message)); },
        RclNode::Qos::Default, 10);

    // 订阅 /GAMEPAD_KEY 话题（按键），参考 basic_server 发出端
    key_sub_ = node_->CreateSubscription(
        "/GAMEPAD_KEY", ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
        [](const void* message, void* user_data) {
            static_cast<DdsCommandInterface*>(user_data)->KeyCallback(
                static_cast<const std_msgs__msg__String*>(message));
        }, this, sizeof(std_msgs__msg__String),
        [](void* m) -> bool { return std_msgs__msg__String__init(static_cast<std_msgs__msg__String*>(m)); },
        [](void* message) { std_msgs__msg__String__fini(static_cast<std_msgs__msg__String*>(message)); },
        RclNode::Qos::Default, 10);

    std::fputs("\n╔════════════════════════════════════════════════╗\n"
               "║              DDS COMMAND INTERFACE              ║\n"
               "╚════════════════════════════════════════════════╝\n"
               "  Topics:\n"
               "    /STEER      → x=Forward, y=Side, yaw=Yaw\n"
               "    /GAMEPAD_KEY → key name string\n"
               "  Keys: L1=Stand  L2=RL Ctrl  R1=Lie Down  R2=Damping\n"
               "\n", stdout);
}

void DdsCommandInterface::Stop() {
    steer_sub_ = RclNode::Subscription();
    key_sub_ = RclNode::Subscription();
    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* DdsCommandInterface::GetUserCommand() {
    return usr_cmd_;
}
