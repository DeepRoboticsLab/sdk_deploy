#pragma once
#include <array>

namespace s10_policy_gains {
struct Gains {
    std::array<float, 4> kp;
    std::array<float, 4> kd;
};

// Out of line so a value-only edit cannot invalidate consumers.
Gains default_gains() noexcept;
}  // namespace s10_policy_gains
