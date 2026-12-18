#include "s10_policy_runner.hpp"

void S10PolicyRunner::LoadDefaultGains() {
    kp_ = Vec4f(80, 80, 80, 0.).replicate(4, 1);
    kd_ = Vec4f(2, 2, 2, 0.8).replicate(4, 1);
}
