#pragma once

#include "common_types.h"
#include "custom_types.h"
using namespace types;
#include "user_command_interface.h"
#include "hardware/dds_ros2_endpoints.hpp"

#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace rclcpp {
class Node;
}

using namespace interface;

class DdsCommandInterface : public UserCommandInterface {
private:
    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<rclcpp::SubscriptionBase> steer_sub_;
    std::shared_ptr<rclcpp::SubscriptionBase> key_sub_;

    std::mutex cmd_mutex_;
    static std::unordered_map<std::string, KeyCode> keyMap;

    void OnSteer(const s10_ros2::SteerSample& sample);
    void OnKey(const std::string& keyStr);

public:
    DdsCommandInterface(RobotName robot_name);
    ~DdsCommandInterface() override;

    void SetNode(std::shared_ptr<rclcpp::Node> node);
    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
};
