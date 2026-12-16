#include "dds_command_interface.hpp"
#include "ros_node.hpp"

#include <cstdio>
#include <cstring>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rmw/types.h>
#include "drdds/msg/steer.h"
#include "std_msgs/msg/string.h"

struct DdsCommandInterface::RosImpl {
    uint64_t steer_sub_id = 0;
    uint64_t key_sub_id = 0;
};

// G20 + G12 兼容映射
KeyCode DdsCommandInterface::LookupKeyCode(const char* key_str) {
    if (!key_str) return KeyCode::UNKNOWN;
    if (std::strcmp(key_str, "G20_KEY_L1") == 0 || std::strcmp(key_str, "G12_KEY_C") == 0) return KeyCode::L1;
    if (std::strcmp(key_str, "G20_KEY_L2") == 0 || std::strcmp(key_str, "G12_KEY_A") == 0) return KeyCode::L2;
    if (std::strcmp(key_str, "G20_KEY_R1") == 0 || std::strcmp(key_str, "G12_KEY_B") == 0) return KeyCode::R1;
    if (std::strcmp(key_str, "G20_KEY_R2") == 0 || std::strcmp(key_str, "G12_KEY_D") == 0) return KeyCode::R2;
    return KeyCode::UNKNOWN;
}

DdsCommandInterface::DdsCommandInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), ros_impl_(std::make_unique<RosImpl>()) {
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

DdsCommandInterface::~DdsCommandInterface() {
    Stop();
}

void DdsCommandInterface::SetNode(std::shared_ptr<s10_ros::Node> node) {
    node_ = std::move(node);
}

void DdsCommandInterface::Start() {
    if (!node_) {
        std::fprintf(stderr, "[DDS] Error: node not set! Call SetNode() first.\n");
        return;
    }

    // 订阅 /STEER 话题（轴指令），参考 basic_server 发出端
    ros_impl_->steer_sub_id = node_->AddSubscription(
        "/STEER",
        ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, Steer),
        10,
        [](void* ud, rcl_subscription_t* sub) {
            auto* self = static_cast<DdsCommandInterface*>(ud);
            drdds__msg__Steer msg;
            drdds__msg__Steer__init(&msg);
            rmw_message_info_t msg_info = rmw_get_zero_initialized_message_info();
            rcl_ret_t take_rc = RCL_RET_OK;
            while ((take_rc = rcl_take(sub, &msg, &msg_info, nullptr)) == RCL_RET_OK) {
                s10_sync::PosixLockGuard lock(self->cmd_mutex_);
                self->usr_cmd_->forward_vel_scale = msg.data.x;
                self->usr_cmd_->side_vel_scale = msg.data.y;
                self->usr_cmd_->turnning_vel_scale = msg.data.yaw;

                static double last_print = s10_sync::MonotonicSec();
                double now = s10_sync::MonotonicSec();
                if (now - last_print >= 0.5) {
                    last_print = now;
                    std::printf("[DDS] Steer X=%g Y=%g Yaw=%g\n",
                                self->usr_cmd_->forward_vel_scale,
                                self->usr_cmd_->side_vel_scale,
                                self->usr_cmd_->turnning_vel_scale);
                    std::fflush(stdout);
                }
            }
            if (take_rc != RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
                rcl_reset_error();
            }
            drdds__msg__Steer__fini(&msg);
        },
        this);

    // 订阅 /GAMEPAD_KEY 话题（按键），参考 basic_server 发出端
    ros_impl_->key_sub_id = node_->AddSubscription(
        "/GAMEPAD_KEY",
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
        10,
        [](void* ud, rcl_subscription_t* sub) {
            auto* self = static_cast<DdsCommandInterface*>(ud);
            std_msgs__msg__String msg;
            std_msgs__msg__String__init(&msg);
            rmw_message_info_t msg_info = rmw_get_zero_initialized_message_info();
            rcl_ret_t take_rc = RCL_RET_OK;
            while ((take_rc = rcl_take(sub, &msg, &msg_info, nullptr)) == RCL_RET_OK) {
                s10_sync::PosixLockGuard lock(self->cmd_mutex_);
                const std::string keyStr(msg.data.data ? msg.data.data : "", msg.data.size);
                std::printf("[DDS] Key: %s\n", keyStr.c_str());

                KeyCode code = LookupKeyCode(keyStr.c_str());
                switch (code) {
                    case KeyCode::L1:
                        if (self->msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
                            || self->msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                            self->usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                            std::printf("[DDS][MODE] Standing Up\n");
                        }
                        break;
                    case KeyCode::L2:
                        if (self->msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                            self->usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                            std::printf("[DDS][MODE] RL Control\n");
                        }
                        break;
                    case KeyCode::R1:
                        if (self->msfb_->GetCurrentState() == RobotMotionState::StandingUp
                            || self->msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                            self->usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                            std::printf("[DDS][MODE] Lie Down\n");
                        }
                        break;
                    case KeyCode::R2:
                        self->usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                        std::printf("[DDS][MODE] Joint Damping\n");
                        break;
                    default:
                        break;
                }
                std::fflush(stdout);
            }
            if (take_rc != RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
                rcl_reset_error();
            }
            std_msgs__msg__String__fini(&msg);
        },
        this);

    std::printf("\n╔════════════════════════════════════════════════╗\n"
                "║              DDS COMMAND INTERFACE              ║\n"
                "╚════════════════════════════════════════════════╝\n"
                "  Topics:\n"
                "    /STEER      → x=Forward, y=Side, yaw=Yaw\n"
                "    /GAMEPAD_KEY → key name string\n"
                "  Keys: L1=Stand  L2=RL Ctrl  R1=Lie Down  R2=Damping\n\n");
    std::fflush(stdout);
}

void DdsCommandInterface::Stop() {
    if (node_ && ros_impl_) {
        if (ros_impl_->steer_sub_id) {
            node_->RemoveSubscription(ros_impl_->steer_sub_id);
            ros_impl_->steer_sub_id = 0;
        }
        if (ros_impl_->key_sub_id) {
            node_->RemoveSubscription(ros_impl_->key_sub_id);
            ros_impl_->key_sub_id = 0;
        }
    }
    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* DdsCommandInterface::GetUserCommand() {
    return usr_cmd_;
}
