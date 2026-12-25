#include "dds_command_interface.hpp"

#if __has_include("rclcpp/generic_subscription.hpp")
#define S10_CMD_USE_RCLCPP_GENERIC_SUB 1
#ifndef RCLCPP__NODE_IMPL_HPP_
#define RCLCPP__NODE_IMPL_HPP_
#endif
#else
#define S10_CMD_USE_RCLCPP_GENERIC_SUB 0
#endif

#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"

#if S10_CMD_USE_RCLCPP_GENERIC_SUB
#include "rclcpp/create_generic_subscription.hpp"
#include "rclcpp/generic_subscription.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "drdds/msg/detail/steer__struct.hpp"
#include "drdds/msg/detail/steer__type_support.hpp"
#include "std_msgs/msg/detail/string__struct.hpp"
#include "std_msgs/msg/detail/string__type_support.hpp"
#else
#include "drdds/msg/steer.hpp"
#include "std_msgs/msg/string.hpp"
#endif

#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

struct DdsCommandInterface::Impl {
    rclcpp::Node::SharedPtr node;
#if S10_CMD_USE_RCLCPP_GENERIC_SUB
    rclcpp::GenericSubscription::SharedPtr steer_sub;
    rclcpp::GenericSubscription::SharedPtr key_sub;
    rclcpp::Serialization<drdds::msg::Steer> ser_steer;
    rclcpp::Serialization<std_msgs::msg::String> ser_key;
#else
    rclcpp::Subscription<drdds::msg::Steer>::SharedPtr steer_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr key_sub;
#endif
    std::mutex cmd_mutex;

    static KeyCode LookupKey(const std::string& key) {
        if (key == "G20_KEY_L1" || key == "G12_KEY_C") return KeyCode::L1;
        if (key == "G20_KEY_L2" || key == "G12_KEY_A") return KeyCode::L2;
        if (key == "G20_KEY_R1" || key == "G12_KEY_B") return KeyCode::R1;
        if (key == "G20_KEY_R2" || key == "G12_KEY_D") return KeyCode::R2;
        return KeyCode::UNKNOWN;
    }
};

DdsCommandInterface::DdsCommandInterface(RobotName robot_name)
    : UserCommandInterface(robot_name), impl_(std::make_unique<Impl>()) {
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

DdsCommandInterface::~DdsCommandInterface() {
    Stop();
}

void DdsCommandInterface::SetNode(std::shared_ptr<rclcpp::Node> node) {
    impl_->node = std::move(node);
}

void DdsCommandInterface::Start() {
    if (!impl_->node) {
        std::fprintf(stderr, "[DDS] Error: node not set! Call SetNode() first.\n");
        return;
    }

    auto handle_steer = [this](const drdds::msg::Steer& msg) {
        std::lock_guard<std::mutex> lock(impl_->cmd_mutex);
        usr_cmd_->forward_vel_scale = msg.data.x;
        usr_cmd_->side_vel_scale = msg.data.y;
        usr_cmd_->turnning_vel_scale = msg.data.yaw;

        static auto last_print = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - last_print).count() >= 0.5) {
            last_print = now;
            std::printf("[DDS] Steer X=%g Y=%g Yaw=%g\n",
                        usr_cmd_->forward_vel_scale,
                        usr_cmd_->side_vel_scale,
                        usr_cmd_->turnning_vel_scale);
        }
    };

    auto handle_key = [this](const std_msgs::msg::String& msg) {
        std::lock_guard<std::mutex> lock(impl_->cmd_mutex);
        const std::string& keyStr = msg.data;
        std::printf("[DDS] Key: %s\n", keyStr.c_str());

        switch (Impl::LookupKey(keyStr)) {
            case KeyCode::L1:
                if (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand ||
                    msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                    std::puts("[DDS][MODE] Standing Up");
                }
                break;
            case KeyCode::L2:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                    std::puts("[DDS][MODE] RL Control");
                }
                break;
            case KeyCode::R1:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp ||
                    msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                    std::puts("[DDS][MODE] Lie Down");
                }
                break;
            case KeyCode::R2:
                usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                std::puts("[DDS][MODE] Joint Damping");
                break;
            default:
                break;
        }
    };

#if S10_CMD_USE_RCLCPP_GENERIC_SUB
    auto topics_if = impl_->node->get_node_topics_interface();
    impl_->steer_sub = rclcpp::create_generic_subscription(
        topics_if, "/STEER", "drdds/msg/Steer", rclcpp::QoS(10),
        [this, handle_steer](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            drdds::msg::Steer msg;
            impl_->ser_steer.deserialize_message(raw.get(), &msg);
            handle_steer(msg);
        });
    impl_->key_sub = rclcpp::create_generic_subscription(
        topics_if, "/GAMEPAD_KEY", "std_msgs/msg/String", rclcpp::QoS(10),
        [this, handle_key](std::shared_ptr<rclcpp::SerializedMessage> raw) {
            std_msgs::msg::String msg;
            impl_->ser_key.deserialize_message(raw.get(), &msg);
            handle_key(msg);
        });
#else
    impl_->steer_sub = impl_->node->create_subscription<drdds::msg::Steer>(
        "/STEER", 10,
        [handle_steer](const drdds::msg::Steer::SharedPtr msg) { handle_steer(*msg); });
    impl_->key_sub = impl_->node->create_subscription<std_msgs::msg::String>(
        "/GAMEPAD_KEY", 10,
        [handle_key](const std_msgs::msg::String::SharedPtr msg) { handle_key(*msg); });
#endif

    std::puts("\n╔════════════════════════════════════════════════╗\n"
              "║              DDS COMMAND INTERFACE              ║\n"
              "╚════════════════════════════════════════════════╝\n"
              "  Topics:\n"
              "    /STEER      → x=Forward, y=Side, yaw=Yaw\n"
              "    /GAMEPAD_KEY → key name string\n"
              "  Keys: L1=Stand  L2=RL Ctrl  R1=Lie Down  R2=Damping\n");
}

void DdsCommandInterface::Stop() {
    if (impl_) {
        if (impl_->steer_sub) impl_->steer_sub.reset();
        if (impl_->key_sub) impl_->key_sub.reset();
    }
    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* DdsCommandInterface::GetUserCommand() {
    return usr_cmd_;
}
