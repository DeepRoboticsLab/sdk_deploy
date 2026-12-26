#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace s10_ros2 {

void Init(int argc, char** argv);
void Shutdown();
bool Ok();

struct RawJointSample {
    float position;
    float velocity;
    float torque;
    float motion_temp;
    float driver_temp;
    uint16_t status_word;
};

struct RawJointCmd {
    float position;
    float velocity;
    float torque;
    float kp;
    float kd;
    uint16_t control_word;
};

using JointsCallback = std::function<void(const RawJointSample*, int, double)>;
using ImuCallback = std::function<void(float, float, float, float, float, float, float, float, float, double)>;
using BatteryCallback = std::function<void(float)>;
using SteerCallback = std::function<void(float, float, float)>;
using KeyCallback = std::function<void(const std::string&)>;

class HardwareTransport {
public:
    explicit HardwareTransport(const std::string& node_name);
    ~HardwareTransport();

    void StartHardwareTopics(int dof_num,
                             JointsCallback on_joints,
                             ImuCallback on_imu,
                             BatteryCallback on_battery);
    void StartCommandTopics(SteerCallback on_steer, KeyCallback on_key);
    void StopCommandTopics();
    void PublishJointsCmd(const RawJointCmd* cmds, int dof_num);
    void SpinSome();
    void Spin();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace s10_ros2
