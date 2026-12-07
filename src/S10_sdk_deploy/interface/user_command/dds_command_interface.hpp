#pragma once

#include "user_command_interface.h"
#include "rcl_node_wrapper.hpp"
#include "drdds/msg/steer.h"
#include "std_msgs/msg/string.h"

#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>

using namespace interface;
using namespace types;

class DdsCommandInterface : public UserCommandInterface {
private:
    rcl_lite::Node::SharedPtr node_;
    std::shared_ptr<rcl_lite::Node::SubEntry> steer_sub_;
    std::shared_ptr<rcl_lite::Node::SubEntry> key_sub_;

    std::mutex cmd_mutex_;

    static bool LookupKey(const std::string& k, KeyCode& out) {
        if (k == "G20_KEY_L1" || k == "G12_KEY_C") { out = KeyCode::L1; return true; }
        if (k == "G20_KEY_L2" || k == "G12_KEY_A") { out = KeyCode::L2; return true; }
        if (k == "G20_KEY_R1" || k == "G12_KEY_B") { out = KeyCode::R1; return true; }
        if (k == "G20_KEY_R2" || k == "G12_KEY_D") { out = KeyCode::R2; return true; }
        return false;
    }

    void SteerCallback(const drdds__msg__Steer* msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        usr_cmd_->forward_vel_scale = msg->data.x;
        usr_cmd_->side_vel_scale = msg->data.y;
        usr_cmd_->turnning_vel_scale = msg->data.yaw;

        static auto last_print = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - last_print).count() >= 0.5) {
            last_print = now;
            std::cout << "[DDS] Steer X=" << usr_cmd_->forward_vel_scale
                      << " Y=" << usr_cmd_->side_vel_scale
                      << " Yaw=" << usr_cmd_->turnning_vel_scale << std::endl;
        }
    }

    void KeyCallback(const std_msgs__msg__String* msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        std::string keyStr(msg->data.data ? msg->data.data : "", msg->data.size);
        std::cout << "[DDS] Key: " << keyStr << std::endl;

        KeyCode code;
        if (LookupKey(keyStr, code)) {
            switch (code) {
                case KeyCode::L1:
                    if (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand ||
                        msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                        usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                        std::cout << "[DDS][MODE] Standing Up" << std::endl;
                    }
                    break;
                case KeyCode::L2:
                    if (msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                        usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                        std::cout << "[DDS][MODE] RL Control" << std::endl;
                    }
                    break;
                case KeyCode::R1:
                    if (msfb_->GetCurrentState() == RobotMotionState::StandingUp ||
                        msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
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
    }

public:
    DdsCommandInterface(RobotName robot_name) : UserCommandInterface(robot_name) {
        std::memset(usr_cmd_, 0, sizeof(UserCommand));
    }

    ~DdsCommandInterface() {
        Stop();
    }

    void SetNode(rcl_lite::Node::SharedPtr node) {
        node_ = std::move(node);
    }

    void Start() override {
        if (!node_) {
            std::cerr << "[DDS] Error: node not set! Call SetNode() first." << std::endl;
            return;
        }

        steer_sub_ = node_->CreateSubscription<
            drdds__msg__Steer, drdds__msg__Steer__init, drdds__msg__Steer__fini>(
            ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, Steer), "/STEER", 10,
            [this](const drdds__msg__Steer* msg) { this->SteerCallback(msg); });

        key_sub_ = node_->CreateSubscription<
            std_msgs__msg__String, std_msgs__msg__String__init, std_msgs__msg__String__fini>(
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/GAMEPAD_KEY", 10,
            [this](const std_msgs__msg__String* msg) { this->KeyCallback(msg); });

        std::cout << "\n╔════════════════════════════════════════════════╗\n"
                  << "║              DDS COMMAND INTERFACE              ║\n"
                  << "╚════════════════════════════════════════════════╝\n"
                  << "  Topics:\n"
                  << "    /STEER      → x=Forward, y=Side, yaw=Yaw\n"
                  << "    /GAMEPAD_KEY → key name string\n"
                  << "  Keys: L1=Stand  L2=RL Ctrl  R1=Lie Down  R2=Damping\n"
                  << "\n";
    }

    void Stop() override {
        if (node_) {
            node_->RemoveSubscription(steer_sub_);
            node_->RemoveSubscription(key_sub_);
        }
        usr_cmd_->forward_vel_scale = 0.0f;
        usr_cmd_->side_vel_scale = 0.0f;
        usr_cmd_->turnning_vel_scale = 0.0f;
    }

    UserCommand* GetUserCommand() override {
        return usr_cmd_;
    }
};
