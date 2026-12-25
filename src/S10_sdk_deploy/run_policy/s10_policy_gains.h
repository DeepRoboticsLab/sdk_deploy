/**
 * @file s10_policy_gains.h
 * @brief Lightweight POD header for S10 RL policy PD gains (kp/kd).
 *
 * Intentionally avoids Eigen, ONNX Runtime, ROS 2, and JSON headers so that
 * tuning kp/kd in s10_policy_gains.cpp recompiles only one tiny leaf object file.
 */
#pragma once

#include <array>

namespace s10_policy {

struct PolicyGains {
    std::array<float, 4> leg_kp;  // [hipx, hipy, knee, wheel] per leg
    std::array<float, 4> leg_kd;  // [hipx, hipy, knee, wheel] per leg
    float warmup_steps;           // ramp-up step count when entering RL control
    float warmup_kp_min_ratio;    // initial kp scale at step 0
    float warmup_kd_scale;        // kd multiplier during warmup
};

const PolicyGains& GetS10PolicyGains();

}  // namespace s10_policy
