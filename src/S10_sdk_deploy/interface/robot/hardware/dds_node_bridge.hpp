#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace rclcpp {
class Node;
}

namespace dds_bridge {

constexpr int kMaxDof = 16;

struct JointStateSample {
    float position[kMaxDof];
    float velocity[kMaxDof];
    float torque[kMaxDof];
    int32_t motion_temp[kMaxDof];
    int32_t driver_temp[kMaxDof];
    uint16_t status_word[kMaxDof];
    double stamp_sec;
};

struct JointCmdSample {
    float position[kMaxDof];
    float velocity[kMaxDof];
    float torque[kMaxDof];
    float kp[kMaxDof];
    float kd[kMaxDof];
    uint16_t control_word[kMaxDof];
};

struct ImuSample {
    float roll;
    float pitch;
    float yaw;
    float acc_x;
    float acc_y;
    float acc_z;
    float omega_x;
    float omega_y;
    float omega_z;
    double stamp_sec;
};

struct BatterySample {
    uint16_t battery_level;
};

struct SteerSample {
    float x;
    float y;
    float yaw;
};

void RuntimeInit(int argc, const char* const* argv);
void RuntimeShutdown();
bool RuntimeOk();
void Spin(const std::shared_ptr<rclcpp::Node>& node);
void SpinSome(const std::shared_ptr<rclcpp::Node>& node);
std::shared_ptr<rclcpp::Node> CreateNode(const std::string& name);

class RobotTransport {
public:
    RobotTransport(
        const std::shared_ptr<rclcpp::Node>& node,
        int dof_num,
        std::function<void(const JointStateSample&)> on_joints,
        std::function<void(const ImuSample&)> on_imu,
        std::function<void(const BatterySample&)> on_battery);
    ~RobotTransport();

    void PublishJointsCmd(const JointCmdSample& cmd, int dof_num);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

class CommandTransport {
public:
    CommandTransport();
    ~CommandTransport();

    void Start(
        const std::shared_ptr<rclcpp::Node>& node,
        std::function<void(const SteerSample&)> on_steer,
        std::function<void(const std::string&)> on_key);
    void Stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace dds_bridge
