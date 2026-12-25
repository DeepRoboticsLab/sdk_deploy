#pragma once

#include "user_command_interface.h"
#include "hardware/dds_endpoints.hpp"

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace rclcpp {
class Node;
}

using namespace interface;
using namespace types;

class DdsCommandInterface : public UserCommandInterface {
private:
    std::shared_ptr<rclcpp::Node> node_;
    std::unique_ptr<dds_endpoints::EndpointHandle> steer_sub_;
    std::unique_ptr<dds_endpoints::EndpointHandle> key_sub_;
    std::mutex cmd_mutex_;

    static std::unordered_map<std::string, KeyCode> keyMap;

    void OnSteer(float x, float y, float yaw);
    void OnKey(const std::string& keyStr);

public:
    explicit DdsCommandInterface(RobotName robot_name);
    ~DdsCommandInterface() override;

    void SetNode(std::shared_ptr<rclcpp::Node> node);
    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
};
