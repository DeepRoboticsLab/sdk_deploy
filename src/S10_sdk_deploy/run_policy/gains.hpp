#pragma once

namespace s10 {
struct PolicyGains {
    // Joint order within each leg: hip x, hip y, knee, wheel.
    float kp[4];
    float kd[4];
};

extern const PolicyGains policy_gains;
}  // namespace s10
