#pragma once

#include <array>

namespace s10_policy {

/**
 * @brief Policy inference PD gain parameters for one leg [hipx, hipy, knee, wheel].
 *
 * Isolated in a standalone zero-heavy-header translation unit (s10_policy_params.cpp)
 * so tuning kp / kd only recompiles a single lightweight file and relinks the tiny
 * parameter shared library without recompiling rclcpp, Eigen, ONNX Runtime, or JSON.
 */
struct PolicyGainParams {
    std::array<float, 4> kp;
    std::array<float, 4> kd;
};

const PolicyGainParams& GetS10PolicyGainParams();

}  // namespace s10_policy
