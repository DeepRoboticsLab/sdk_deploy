#include "policy_gains.h"

namespace s10 {
// Replicated across all four legs. Wheels use velocity control (kp = 0).
const float kp[4] = {80, 80, 80, 0};
const float kd[4] = {2, 2, 2, 0.8f};
}
