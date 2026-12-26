#pragma once
#include <cstdint>
#include <memory>
#include <string>

// Values exchanged by the controller and ROS. These are not wire layouts.
// The adapter uses the generated message types for all middleware calls.
namespace s10 {
struct Joint {
    float position, velocity, torque, motion_temp, driver_temp;
    uint16_t status_word;
};
struct Command {
    float position, velocity, torque, kp, kd;
    uint16_t control_word;
};
struct Imu {
    float roll, pitch, yaw, acc_x, acc_y, acc_z, omega_x, omega_y, omega_z;
};
struct Feedback {
    virtual void joints(const Joint (&data)[16], double stamp) = 0;
    virtual void imu(const Imu& data, double stamp) = 0;
    virtual void battery(uint8_t level) = 0;
};
struct Remote {
    virtual void steer(float x, float y, float yaw) = 0;
    virtual void key(const std::string& name) = 0;
};
class Transport {
public:
    virtual ~Transport() = default;
    virtual void publish(const Command (&data)[16]) = 0;
    virtual void setRemote(Remote* receiver) = 0;
    virtual void poll(bool wait) = 0;
};
std::shared_ptr<Transport> connect(Feedback& receiver);
bool running();
void initialize();
}
