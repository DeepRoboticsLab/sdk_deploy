#pragma once
#include <array>

// Per-leg order: hip-x, hip-y, knee, wheel. Loaded once by each policy runner.
struct S10PolicyGains {
    std::array<float, 4> kp;
    std::array<float, 4> kd;
};

S10PolicyGains GetS10PolicyGains();
