#pragma once

namespace s10_gains {
// Per-leg order: hip X, hip Y, knee, wheel. Values live in policy_gains.cpp.
extern const float kp[4];
extern const float kd[4];
}  // namespace s10_gains
