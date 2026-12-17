/**
 * @file s10_policy_gains.cpp
 * @brief Pure POD leaf translation unit for S10 RL policy kp/kd parameters.
 *
 * Modify leg_kp / leg_kd here to trigger an ultra-fast incremental rebuild
 * (recompiles only s10_policy_gains.cpp.o and relinks rl_deploy).
 */
#include "s10_policy_gains.h"

namespace s10_policy {

const PolicyGains& GetS10PolicyGains() {
    // Per-leg PD gains: {hipx, hipy, knee, wheel}
    static const PolicyGains kGains = {
        /* leg_kp */              {80.0f, 80.0f, 80.0f, 0.0f},
        /* leg_kd */              {2.0f,  2.0f,  2.0f,  0.8f},
        /* warmup_steps */        150.0f,
        /* warmup_kp_min_ratio */ 0.2f,
        /* warmup_kd_scale */     1.5f,
    };
    return kGains;
}

}  // namespace s10_policy
