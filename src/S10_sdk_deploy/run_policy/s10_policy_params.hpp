#pragma once
#include <array>

namespace s10_policy_params {
const std::array<float, 4>& GetLegWheelKp();
const std::array<float, 4>& GetLegWheelKd();
}  // namespace s10_policy_params
