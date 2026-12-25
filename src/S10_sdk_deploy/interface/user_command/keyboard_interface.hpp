// keyboard_interface.hpp
#pragma once

#include "user_command_interface.h"
#include "custom_types.h"
#include <atomic>
#include <mutex>
#include <thread>

using namespace interface;
using namespace types;

class KeyboardInterface : public UserCommandInterface
{
private:
    std::atomic<bool> running_{false};
    std::thread kb_thread_;
    mutable std::mutex keys_mutex_;

    float max_forward_ = 1.0f;
    float max_side_    = 0.6f;
    float max_yaw_     = 1.0f;

    // 6 velocity keys: w(0), s(1), a(2), d(3), q(4), e(5)
    bool held_keys_[6] = {false, false, false, false, false, false};
    double last_seen_time_[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    const double key_timeout_ms_ = 500.0;

    static int velocity_key_index(char k);
    void ClipNumber(float& num, float low, float high);
    double GetCurrentTimeStamp();
    static void setup_raw_mode();
    static void restore_terminal();
    void compute_velocity_from_held_keys(float& fwd, float& side, float& yaw);
    void process_mode_command(char k);
    void keyboard_loop();

public:
    KeyboardInterface(RobotName robot_name);
    ~KeyboardInterface() override;

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
    void set_max_velocities(float fwd, float side, float yaw);
};
