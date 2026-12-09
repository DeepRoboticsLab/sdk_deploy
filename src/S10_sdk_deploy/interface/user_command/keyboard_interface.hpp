// keyboard_interface.hpp
#pragma once

#include "user_command_interface.h"
#include "custom_types.h"
#include <atomic>
#include <mutex>
#include <termios.h>
#include <thread>

using namespace interface;
using namespace types;

class KeyboardInterface : public UserCommandInterface
{
private:
    std::atomic<bool> running_{false};
    std::thread kb_thread_;
    mutable std::mutex keys_mutex_;
    termios original_termios_{};
    bool has_original_termios_ = false;
    int original_stdin_flags_ = -1;

    float max_forward_ = 1.0f;
    float max_side_    = 0.6f;
    float max_yaw_     = 1.0f;

    bool held_keys_[256]{};
    double last_seen_time_[256]{};

    static bool is_velocity_key(char k);
    const double key_timeout_ms_ = 500.0;

    void ClipNumber(float& num, float low, float high);
    double GetCurrentTimeStamp();
    bool setup_raw_mode();
    void restore_terminal();
    void compute_velocity_from_held_keys(float& fwd, float& side, float& yaw);
    void process_mode_command(char k);
    void keyboard_loop();

public:
    KeyboardInterface(RobotName robot_name);
    ~KeyboardInterface();

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
    void set_max_velocities(float fwd, float side, float yaw);
};
