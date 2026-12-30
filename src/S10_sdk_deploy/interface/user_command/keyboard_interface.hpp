#pragma once

#include "user_command_interface.h"
#include "custom_types.h"
#include <atomic>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>

using namespace interface;
using namespace types;

class KeyboardInterface : public UserCommandInterface {
private:
    std::atomic<bool> running_{false};
    std::thread kb_thread_;
    mutable std::mutex keys_mutex_;

    float max_forward_ = 1.0f;
    float max_side_    = 0.6f;
    float max_yaw_     = 1.0f;

    std::unordered_set<char> held_keys_;
    std::unordered_map<char, double> last_seen_time_;

    const std::unordered_set<char> velocity_keys_ = {'w', 's', 'a', 'd', 'q', 'e'};
    const double key_timeout_ms_ = 500.0;

    void ClipNumber(float& num, float low, float high);
    double GetCurrentTimeStamp();
    static void setup_raw_mode();
    static void restore_terminal();
    void compute_velocity_from_held_keys(float& fwd, float& side, float& yaw);
    void process_mode_command(char k);
    void keyboard_loop();

public:
    explicit KeyboardInterface(RobotName robot_name);
    ~KeyboardInterface() override;

    void Start() override;
    void Stop() override;
    UserCommand* GetUserCommand() override;
    void set_max_velocities(float fwd, float side, float yaw);
};
