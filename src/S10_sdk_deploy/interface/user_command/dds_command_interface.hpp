/**
 * @file dds_command_interface.hpp
 * @brief DDS-based user command interface via ROS 2 topic subscription
 *        参考 basic_server 发出端，订阅 /STEER 和 /GAMEPAD_KEY 话题
 * @author DeepRobotics
 * @version 2.0
 * @date 2026-08-27
 *
 * @copyright Copyright (c) 2026  DeepRobotics
 *
 */
#pragma once

#include "user_command_interface.h"
#ifdef S10_COMPACT_ROS
#include "drdds/msg/detail/steer__struct.hpp"
#include "std_msgs/msg/detail/string__struct.hpp"
#else
#include "drdds/msg/steer.hpp"
#include "std_msgs/msg/string.hpp"
#endif
#include "ros_channels.h"

#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>

using namespace interface;
using namespace types;

class DdsCommandInterface : public UserCommandInterface {
private:
    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<s10_ros::Input<drdds::msg::Steer>> steer_sub_;
    std::shared_ptr<s10_ros::Input<std_msgs::msg::String>> key_sub_;

    std::mutex cmd_mutex_;

    // 按键名 → KeyCode 映射（与 gamepad_interface.hpp 保持一致，兼容 G20/G12）
    static KeyCode KeyFor(const std::string& key) {
        if (key == "G20_KEY_L1" || key == "G12_KEY_C") return KeyCode::L1;
        if (key == "G20_KEY_L2" || key == "G12_KEY_A") return KeyCode::L2;
        if (key == "G20_KEY_R1" || key == "G12_KEY_B") return KeyCode::R1;
        if (key == "G20_KEY_R2" || key == "G12_KEY_D") return KeyCode::R2;
        return KeyCode::UNKNOWN;
    }

    void SteerCallback(const drdds::msg::Steer::SharedPtr msg) {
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
            std::cout << "[DDS] Steer X=" << usr_cmd_->forward_vel_scale
                      << " Y=" << usr_cmd_->side_vel_scale
                      << " Yaw=" << usr_cmd_->turnning_vel_scale << std::endl;
        }
    }

    void KeyCallback(const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        const std::string& keyStr = msg->data;
        std::cout << "[DDS] Key: " << keyStr << std::endl;

        if (const auto code = KeyFor(keyStr); code != KeyCode::UNKNOWN) {
            switch (code) {
                case KeyCode::L1:
                    if (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
                        || msfb_->GetCurrentState() == RobotMotionState::LieDown) {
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
                    if (msfb_->GetCurrentState() == RobotMotionState::StandingUp
                        || msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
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

    /**
     * @brief 设置 ROS 2 节点（需在 Start 前调用）
     * @param node  共享的 rclcpp 节点指针
     */
    void SetNode(std::shared_ptr<rclcpp::Node> node) {
        node_ = node;
    }

    void Start() override {
        if (!node_) {
            std::cerr << "[DDS] Error: node not set! Call SetNode() first." << std::endl;
            return;
        }

        // 订阅 /STEER 话题（轴指令），参考 basic_server 发出端
        steer_sub_ = s10_ros::subscribe<drdds::msg::Steer, &DdsCommandInterface::SteerCallback>(node_,
            "/STEER", 10, this);

        // 订阅 /GAMEPAD_KEY 话题（按键），参考 basic_server 发出端
        key_sub_ = s10_ros::subscribe<std_msgs::msg::String, &DdsCommandInterface::KeyCallback>(node_,
            "/GAMEPAD_KEY", 10, this);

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
        if (steer_sub_) steer_sub_.reset();
        if (key_sub_) key_sub_.reset();
        usr_cmd_->forward_vel_scale = 0.0f;
        usr_cmd_->side_vel_scale = 0.0f;
        usr_cmd_->turnning_vel_scale = 0.0f;
    }

    UserCommand* GetUserCommand() override {
        return usr_cmd_;
    }
};
