#pragma once

#include "protocol_types.h"
#include <cstdio>
#include <cstring>

using namespace types;

class MotionStateFeedback {
private:
    uint8_t current_state_;
    uint8_t current_gait_;
    uint8_t last_state_;
    uint8_t last_gait_;

    float current_vel_[3];
    float cmd_vel_[3];
    float max_vel_[3];

    union {
        struct {
            uint32_t joint_pos_limit : 1;
            uint32_t posture_limit : 1;
            uint32_t reserved : 30;
        } error_code_bit_;
        uint32_t error_code_;
    };

public:
    MotionStateFeedback() {
        std::memset(this, 0, sizeof(MotionStateFeedback));
        std::puts("Motion State Feedback");
    }
    ~MotionStateFeedback() = default;

    void UpdateCurrentState(int state) {
        if (uint8_t(state) != current_state_) {
            last_state_ = current_state_;
            current_state_ = uint8_t(state);
        }
    }

    void UpdateCurrentGait(uint8_t gait) {
        if (gait != current_gait_) {
            last_gait_ = current_gait_;
            current_gait_ = gait;
        }
    }

    void ClearMotionError() { error_code_ = 0; }
    void SetJointPosLimitError() { error_code_bit_.joint_pos_limit = 1; }
    void SetPostureLimitError() { error_code_bit_.posture_limit = 1; }

    inline uint8_t GetCurrentState() { return current_state_; }
    inline uint8_t GetCurrentGait() { return current_gait_; }
    inline uint8_t GetLastState() { return last_state_; }
    inline uint8_t GetLastGait() { return last_gait_; }
};
