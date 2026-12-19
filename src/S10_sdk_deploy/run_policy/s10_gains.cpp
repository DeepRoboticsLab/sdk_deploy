#include "s10_gains.hpp"

namespace s10 {
const Gains policy_gains{
    {80.f, 80.f, 80.f, 0.f},  // kp
    {2.f, 2.f, 2.f, 0.8f},    // kd
};
}  // namespace s10
