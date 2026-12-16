#include "keyboard_interface.hpp"
#include "s10_math.h"

#include <cctype>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

int KeyboardInterface::velocity_key_index(char k) {
    switch (k) {
        case 'w': return 0;
        case 's': return 1;
        case 'a': return 2;
        case 'd': return 3;
        case 'q': return 4;
        case 'e': return 5;
        default:  return -1;
    }
}

void KeyboardInterface::ClipNumber(float& num, float low, float high) {
    if (num < low) num = low;
    if (num > high) num = high;
}

double KeyboardInterface::GetCurrentTimeStamp() {
    static const double start = s10_sync::MonotonicMs();
    return s10_sync::MonotonicMs() - start;
}

void KeyboardInterface::setup_raw_mode() {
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

void KeyboardInterface::restore_terminal() {
    termios t{};
    tcgetattr(STDIN_FILENO, &t);
    t.c_lflag |= (ECHO | ICANON);
    tcsetattr(STDIN_FILENO, TCSANOW, &t);
}

void KeyboardInterface::compute_velocity_from_held_keys(float& fwd, float& side, float& yaw) {
    fwd = 0.0f;
    side = 0.0f;
    yaw = 0.0f;

    s10_sync::PosixLockGuard lock(keys_mutex_);

    if (held_keys_[0]) fwd += max_forward_;
    if (held_keys_[1]) fwd -= max_forward_;
    if (held_keys_[2]) side += max_side_;
    if (held_keys_[3]) side -= max_side_;
    if (held_keys_[4]) yaw += max_yaw_;
    if (held_keys_[5]) yaw -= max_yaw_;

    ClipNumber(fwd, -max_forward_, max_forward_);
    ClipNumber(side, -max_side_, max_side_);
    ClipNumber(yaw, -max_yaw_, max_yaw_);
}

void KeyboardInterface::process_mode_command(char k) {
    if (k == 'r') {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
        std::printf("[MODE] Joint Damping\n");
    }
    else if (k == 'z' && (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
        || msfb_->GetCurrentState() == RobotMotionState::LieDown)) {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
        std::printf("[MODE] Standing Up\n");
    }
    else if (k == 'c' && msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
        std::printf("[MODE] RL Control\n");
    }
    else if (k == 'x' && (msfb_->GetCurrentState() == RobotMotionState::StandingUp
        || msfb_->GetCurrentState() == RobotMotionState::RLControlMode)) {
        usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
        std::printf("[MODE] Lie Down\n");
    }
    std::fflush(stdout);
}

void KeyboardInterface::keyboard_loop() {
    setup_raw_mode();

    std::printf("\n╔════════════════════════════════════════════════╗\n"
                "║      KEYBOARD TELEOP - MULTI-KEY READY         ║\n"
                "╚════════════════════════════════════════════════╝\n"
                "  Movement:  W/S (forward/back)  A/D (left/right)\n"
                "  Rotation:  Q (CCW)  E (CW)\n"
                "  Mode:      R (damping)  Z (stand)  C (control)  X (liedown)\n\n");
    std::fflush(stdout);

    char ch;

    while (running_) {
        double now = GetCurrentTimeStamp();
        usr_cmd_->time_stamp = now;

        while (read(STDIN_FILENO, &ch, 1) == 1) {
            char k = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));

            if (k == 'r' || k == 'z' || k == 'c' || k == 'x') {
                process_mode_command(k);
                continue;
            }

            int idx = velocity_key_index(k);
            if (idx >= 0) {
                s10_sync::PosixLockGuard lock(keys_mutex_);
                held_keys_[idx] = true;
                last_seen_time_[idx] = now;
            }
        }

        {
            s10_sync::PosixLockGuard lock(keys_mutex_);
            for (int i = 0; i < 6; ++i) {
                if (held_keys_[i] && (now - last_seen_time_[i] > key_timeout_ms_)) {
                    held_keys_[i] = false;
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

        usleep(5000);
    }

    restore_terminal();
    std::printf("\n[KEYBOARD] Stopped.\n");
}

KeyboardInterface::KeyboardInterface(RobotName robot_name) : UserCommandInterface(robot_name) {
    std::printf("[KeyboardInterface] Initialized with multi-key support\n");
    std::fflush(stdout);
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

KeyboardInterface::~KeyboardInterface() {
    Stop();
}

void KeyboardInterface::Start() {
    if (running_) return;
    running_ = true;
    kb_thread_.StartMember<KeyboardInterface, &KeyboardInterface::keyboard_loop>(this);
}

void KeyboardInterface::Stop() {
    running_ = false;
    kb_thread_.Join();

    s10_sync::PosixLockGuard lock(keys_mutex_);
    for (int i = 0; i < 6; ++i) {
        held_keys_[i] = false;
        last_seen_time_[i] = 0.0;
    }

    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* KeyboardInterface::GetUserCommand() {
    return usr_cmd_;
}

void KeyboardInterface::set_max_velocities(float fwd, float side, float yaw) {
    max_forward_ = s10_math::fabs(fwd);
    max_side_    = s10_math::fabs(side);
    max_yaw_     = s10_math::fabs(yaw);
    std::printf("[CONFIG] Max velocities: fwd=%g side=%g yaw=%g\n",
                max_forward_, max_side_, max_yaw_);
}
