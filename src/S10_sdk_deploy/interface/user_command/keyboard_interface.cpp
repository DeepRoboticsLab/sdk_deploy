#include "keyboard_interface.hpp"

#include <cerrno>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <initializer_list>
#include <thread>
#include <unistd.h>

void KeyboardInterface::ClipNumber(float& num, float low, float high)
{
    if (num < low) num = low;
    if (num > high) num = high;
}

double KeyboardInterface::GetCurrentTimeStamp()
{
    static auto start = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(now - start).count();
}

bool KeyboardInterface::setup_raw_mode()
{
    termios t{};
    const bool has_termios = tcgetattr(STDIN_FILENO, &t) == 0;
    if (!has_termios && errno != ENOTTY) return false;
    const int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags == -1) return false;

    if (has_termios) {
        termios raw = t;
        raw.c_lflag &= ~(ECHO | ICANON);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == -1) return false;
    }
    if (fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) == -1) {
        if (has_termios) tcsetattr(STDIN_FILENO, TCSANOW, &t);
        return false;
    }
    original_termios_ = t;
    has_original_termios_ = has_termios;
    original_stdin_flags_ = flags;
    return true;
}

void KeyboardInterface::restore_terminal()
{
    if (has_original_termios_) tcsetattr(STDIN_FILENO, TCSANOW, &original_termios_);
    fcntl(STDIN_FILENO, F_SETFL, original_stdin_flags_);
}

bool KeyboardInterface::is_velocity_key(char k)
{
    return k == 'w' || k == 's' || k == 'a' || k == 'd' || k == 'q' || k == 'e';
}

void KeyboardInterface::compute_velocity_from_held_keys(float& fwd, float& side, float& yaw)
{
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

void KeyboardInterface::process_mode_command(char k)
{
    if (k == 'r') {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
        std::fputs("[MODE] Joint Damping\n", stdout);
        std::fflush(stdout);
    }
    else if (k == 'z' && (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
        || msfb_->GetCurrentState() == RobotMotionState::LieDown)) {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
        std::fputs("[MODE] Standing Up\n", stdout);
        std::fflush(stdout);
    }
    else if (k == 'c' && msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
        std::fputs("[MODE] RL Control\n", stdout);
        std::fflush(stdout);
    }
    else if (k == 'x' && (msfb_->GetCurrentState() == RobotMotionState::StandingUp
        || msfb_->GetCurrentState() == RobotMotionState::RLControlMode)) {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
        std::fputs("[MODE] Lie Down\n", stdout);
        std::fflush(stdout);
    }
}

void KeyboardInterface::keyboard_loop()
{
    if (!setup_raw_mode()) return;

    std::fputs("\n╔════════════════════════════════════════════════╗\n"
               "║      KEYBOARD TELEOP - MULTI-KEY READY         ║\n"
               "╚════════════════════════════════════════════════╝\n"
               "  Movement:  W/S (forward/back)  A/D (left/right)\n"
               "  Rotation:  Q (CCW)  E (CW)\n"
               "  Mode:      R (damping)  Z (stand)  C (control)  X (liedown)\n"
               "\n", stdout);
    std::fflush(stdout);

    char ch;

    while (running_) {
        double now = GetCurrentTimeStamp();
        usr_cmd_->time_stamp = now;

        // Read all available keyboard input
        while (read(STDIN_FILENO, &ch, 1) == 1) {
            char k = std::tolower(static_cast<unsigned char>(ch));

            // Handle mode commands
            if (k == 'r' || k == 'z' || k == 'c' || k == 'x') {
                process_mode_command(k);
                continue;
            }

            // Track velocity keys
            if (is_velocity_key(k)) {
                const auto index = static_cast<unsigned char>(k);
                std::lock_guard<std::mutex> lock(keys_mutex_);
                held_keys_[index] = true;
                last_seen_time_[index] = now;
            }
        }

        // Remove keys that haven't been seen recently (released)
        {
            std::lock_guard<std::mutex> lock(keys_mutex_);
            for (char k : {'w', 's', 'a', 'd', 'q', 'e'}) {
                const auto index = static_cast<unsigned char>(k);
                if (held_keys_[index] && now - last_seen_time_[index] > key_timeout_ms_) {
                    held_keys_[index] = false;
                    last_seen_time_[index] = 0.0;
                }
            }
        }

        // Compute velocity from all currently held keys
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
    std::fputs("\n[KEYBOARD] Stopped.\n", stdout);
    std::fflush(stdout);
}

KeyboardInterface::KeyboardInterface(RobotName robot_name)
    : UserCommandInterface(robot_name)
{
    std::fputs("[KeyboardInterface] Initialized with multi-key support\n", stdout);
    std::fflush(stdout);
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

KeyboardInterface::~KeyboardInterface()
{
    Stop();
}

void KeyboardInterface::Start()
{
    if (running_) return;
    running_ = true;
    kb_thread_ = std::thread(&KeyboardInterface::keyboard_loop, this);
}

void KeyboardInterface::Stop()
{
    running_ = false;
    if (kb_thread_.joinable()) {
        kb_thread_.join();
    }

    std::lock_guard<std::mutex> lock(keys_mutex_);
    std::memset(held_keys_, 0, sizeof(held_keys_));
    std::memset(last_seen_time_, 0, sizeof(last_seen_time_));

    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* KeyboardInterface::GetUserCommand()
{
    return usr_cmd_;
}

void KeyboardInterface::set_max_velocities(float fwd, float side, float yaw)
{
    std::lock_guard<std::mutex> lock(keys_mutex_);
    max_forward_ = std::abs(fwd);
    max_side_    = std::abs(side);
    max_yaw_     = std::abs(yaw);
    std::printf("[CONFIG] Max velocities: fwd=%g side=%g yaw=%g\n",
                max_forward_, max_side_, max_yaw_);
    std::fflush(stdout);
}
