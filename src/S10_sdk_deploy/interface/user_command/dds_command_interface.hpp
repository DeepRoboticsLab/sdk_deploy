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
#include "posix_sync.hpp"

#include <memory>
#include <string>

using namespace interface;
using namespace types;

namespace s10_ros {
class Node;
}

class DdsCommandInterface : public UserCommandInterface {
private:
    struct RosImpl;
    std::unique_ptr<RosImpl> ros_impl_;
    std::shared_ptr<s10_ros::Node> node_;
    s10_sync::PosixMutex cmd_mutex_;

    static KeyCode LookupKeyCode(const char* key_str);

public:
    DdsCommandInterface(RobotName robot_name);
    ~DdsCommandInterface() override;

    /**
     * @brief 设置 ROS 2 节点（需在 Start 前调用）
     * @param node  共享的 ROS 2 节点指针
     */
    void SetNode(std::shared_ptr<s10_ros::Node> node);

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
};
