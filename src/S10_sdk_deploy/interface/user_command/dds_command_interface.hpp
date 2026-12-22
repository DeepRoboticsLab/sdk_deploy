/**
 * @file dds_command_interface.hpp
 * @brief DDS-based user command interface via ROS 2 topic subscription
 * @author DeepRobotics
 * @version 2.0
 * @date 2026-08-27
 *
 * @copyright Copyright (c) 2026  DeepRobotics
 *
 */
#pragma once

#include "user_command_interface.h"

#include <memory>
#include <mutex>
#include <string>

namespace rclcpp {
class Node;
}

using namespace interface;
using namespace types;

class DdsCommandInterface : public UserCommandInterface {
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::mutex cmd_mutex_;

    // 按键名 → KeyCode 轻量查表（与 gamepad_interface.hpp 保持一致，兼容 G20/G12）
    static bool LookupKeyCode(const std::string& key, KeyCode& out);

public:
    DdsCommandInterface(RobotName robot_name);
    ~DdsCommandInterface() override;

    void SetNode(std::shared_ptr<rclcpp::Node> node);
    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
};
