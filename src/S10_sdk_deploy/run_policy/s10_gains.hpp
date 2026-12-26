#pragma once
#include <array>

// One leg, in SDK joint order. Repeated for FL, FR, HL and HR.
struct S10Gains {
    std::array<float, 4> kp;
    std::array<float, 4> kd;
};

S10Gains s10PolicyGains();
