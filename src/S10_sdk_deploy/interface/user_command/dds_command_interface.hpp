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
#include "rcl_node_wrapper.hpp"

#include <memory>
#include <mutex>

struct drdds__msg__Steer;
struct std_msgs__msg__String;

class DdsCommandInterface : public interface::UserCommandInterface {
private:
    std::shared_ptr<RclNode> node_;
    RclNode::Subscription steer_sub_;
    RclNode::Subscription key_sub_;
    std::mutex cmd_mutex_;

    void SteerCallback(const drdds__msg__Steer* msg);
    void KeyCallback(const std_msgs__msg__String* msg);

public:
    DdsCommandInterface(RobotName robot_name);
    ~DdsCommandInterface() override;

    // 设置共享的纯 C ROS 2 节点（需在 Start 前调用）。
    void SetNode(std::shared_ptr<RclNode> node) { node_ = std::move(node); }

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
};
