#pragma once

namespace s10 {
// One leg in robot order: hip X, hip Y, knee, wheel.
struct Gains {
    float kp[4];
    float kd[4];
};
extern const Gains policy_gains;
}  // namespace s10
