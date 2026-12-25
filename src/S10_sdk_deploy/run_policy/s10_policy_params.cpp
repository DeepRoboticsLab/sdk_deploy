#include "s10_policy_params.hpp"

namespace s10_policy_params {

const std::array<float, 4>& GetLegWheelKp() {
    static const std::array<float, 4> kKp = {80.0f, 80.0f, 80.0f, 0.0f};
    return kKp;
}

const std::array<float, 4>& GetLegWheelKd() {
    static const std::array<float, 4> kKd = {2.0f, 2.0f, 2.0f, 0.8f};
    return kKd;
}

}  // namespace s10_policy_params
