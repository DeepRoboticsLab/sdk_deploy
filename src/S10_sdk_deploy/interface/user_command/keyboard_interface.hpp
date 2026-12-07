#pragma once

#include "user_command_interface.h"
#include "custom_types.h"
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <mutex>
#include <termios.h>
#include <thread>
#include <unistd.h>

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

    bool held_keys_[128]{};
    double last_seen_time_[128]{};
    const double key_timeout_ms_ = 500.0;

    static bool is_velocity_key(unsigned char k) {
        return k == 'w' || k == 's' || k == 'a' || k == 'd' || k == 'q' || k == 'e';
    }

    void ClipNumber(float& num, float low, float high) {
        if (num < low) num = low;
        if (num > high) num = high;
    }

    double GetCurrentTimeStamp() {
        static auto start = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration<double, std::milli>(now - start).count();
    }

    static void setup_raw_mode() {
        termios t{};
        tcgetattr(STDIN_FILENO, &t);
        termios raw = t;
        raw.c_lflag &= ~(ECHO | ICANON);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    }

    static void restore_terminal() {
        termios t{};
        tcgetattr(STDIN_FILENO, &t);
        t.c_lflag |= (ECHO | ICANON);
        tcsetattr(STDIN_FILENO, TCSANOW, &t);
    }

    void compute_velocity_from_held_keys(float& fwd, float& side, float& yaw) {
        fwd = 0.0f;
        side = 0.0f;
        yaw = 0.0f;
        std::lock_guard<std::mutex> lock(keys_mutex_);
        if (held_keys_['w']) fwd += max_forward_;
        if (held_keys_['s']) fwd -= max_forward_;
        if (held_keys_['a']) side += max_side_;
        if (held_keys_['d']) side -= max_side_;
        if (held_keys_['q']) yaw += max_yaw_;
        if (held_keys_['e']) yaw -= max_yaw_;
        ClipNumber(fwd, -max_forward_, max_forward_);
        ClipNumber(side, -max_side_, max_side_);
        ClipNumber(yaw, -max_yaw_, max_yaw_);
    }

    void process_mode_command(char k) {
        if (k == 'r') {
            usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
            std::cout << "[MODE] Joint Damping\n";
        } else if (k == 'z' && (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
            || msfb_->GetCurrentState() == RobotMotionState::LieDown)) {
            usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
            std::cout << "[MODE] Standing Up\n";
        } else if (k == 'c' && msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
            usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
            std::cout << "[MODE] RL Control\n";
        } else if (k == 'x' && (msfb_->GetCurrentState() == RobotMotionState::StandingUp
            || msfb_->GetCurrentState() == RobotMotionState::RLControlMode)) {
            usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
            std::cout << "[MODE] Lie Down\n";
        }
    }

    void keyboard_loop() {
        setup_raw_mode();
        std::cout << "\n╔════════════════════════════════════════════════╗\n"
                  << "║      KEYBOARD TELEOP - MULTI-KEY READY         ║\n"
                  << "╚════════════════════════════════════════════════╝\n"
                  << "  Movement:  W/S (forward/back)  A/D (left/right)\n"
                  << "  Rotation:  Q (CCW)  E (CW)\n"
                  << "  Mode:      R (damping)  Z (stand)  C (control)  X (liedown)\n"
                  << "\n";
        constexpr unsigned char vkeys[6] = {'w', 's', 'a', 'd', 'q', 'e'};
        char ch;
        while (running_) {
            double now = GetCurrentTimeStamp();
            usr_cmd_->time_stamp = now;
            while (read(STDIN_FILENO, &ch, 1) == 1) {
                unsigned char k = static_cast<unsigned char>(std::tolower(static_cast<unsigned char>(ch)));
                if (k == 'r' || k == 'z' || k == 'c' || k == 'x') {
                    process_mode_command(static_cast<char>(k));
                    continue;
                }
                if (is_velocity_key(k)) {
                    std::lock_guard<std::mutex> lock(keys_mutex_);
                    held_keys_[k] = true;
                    last_seen_time_[k] = now;
                }
            }
            {
                std::lock_guard<std::mutex> lock(keys_mutex_);
                for (unsigned char k : vkeys) {
                    if (held_keys_[k] && (now - last_seen_time_[k] > key_timeout_ms_)) {
                        held_keys_[k] = false;
                        last_seen_time_[k] = 0.0;
                    }
                }
            }
            float fwd = 0.0f, side = 0.0f, yaw = 0.0f;
            if (msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                compute_velocity_from_held_keys(fwd, side, yaw);
            }
            usr_cmd_->forward_vel_scale  = fwd;
            usr_cmd_->side_vel_scale     = side;
            usr_cmd_->turnning_vel_scale = yaw;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        restore_terminal();
        std::cout << "\n[KEYBOARD] Stopped.\n";
    }

public:
    KeyboardInterface(RobotName robot_name) : UserCommandInterface(robot_name) {
        std::cout << "[KeyboardInterface] Initialized with multi-key support\n";
        std::memset(usr_cmd_, 0, sizeof(UserCommand));
    }

    ~KeyboardInterface() { Stop(); }

    void Start() override {
        if (running_) return;
        running_ = true;
        kb_thread_ = std::thread(&KeyboardInterface::keyboard_loop, this);
    }

    void Stop() override {
        running_ = false;
        if (kb_thread_.joinable()) kb_thread_.join();
        std::lock_guard<std::mutex> lock(keys_mutex_);
        std::memset(held_keys_, 0, sizeof(held_keys_));
        std::memset(last_seen_time_, 0, sizeof(last_seen_time_));
        usr_cmd_->forward_vel_scale = 0.0f;
        usr_cmd_->side_vel_scale = 0.0f;
        usr_cmd_->turnning_vel_scale = 0.0f;
    }

    UserCommand* GetUserCommand() override { return usr_cmd_; }

    void set_max_velocities(float fwd, float side, float yaw) {
        max_forward_ = std::fabs(fwd);
        max_side_    = std::fabs(side);
        max_yaw_     = std::fabs(yaw);
        std::cout << "[CONFIG] Max velocities: fwd=" << max_forward_
                  << " side=" << max_side_
                  << " yaw=" << max_yaw_ << "\n";
    }
};
