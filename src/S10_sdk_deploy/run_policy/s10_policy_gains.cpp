// Keep this translation unit dependency-free so gain-only edits stay tiny.
// Edit these two base values for the three swing joints: 80 -> 85, 2 -> 2.2.
const float kp_ = 80.0f;
const float kd_ = 2.0f;

namespace {
const float kDefaultKp[16] = {
    kp_, kp_, kp_, 0.0f,
    kp_, kp_, kp_, 0.0f,
    kp_, kp_, kp_, 0.0f,
    kp_, kp_, kp_, 0.0f,
};

const float kDefaultKd[16] = {
    kd_, kd_, kd_, 0.8f,
    kd_, kd_, kd_, 0.8f,
    kd_, kd_, kd_, 0.8f,
    kd_, kd_, kd_, 0.8f,
};
}

const float* GetDefaultKp() noexcept {
    return kDefaultKp;
}

const float* GetDefaultKd() noexcept {
    return kDefaultKd;
}
