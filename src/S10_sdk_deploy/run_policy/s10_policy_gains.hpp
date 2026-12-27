#pragma once

#include <array>

namespace s10_policy {

struct PolicyGains {
    std::array<float, 4> kp_per_leg;
    std::array<float, 4> kd_per_leg;
};

PolicyGains GetS10PolicyGains();

}  // namespace s10_policy
