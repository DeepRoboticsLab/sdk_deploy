/**
 * @file s10_policy_gains.cpp
 * @brief S10 policy inference PD gains (kp / kd).
 *
 * Modifying kp or kd here only recompiles this lightweight translation unit
 * and relinks rl_deploy without triggering unrelated files.
 */
#include "s10_policy_gains.hpp"

namespace s10_policy {

PolicyGains GetS10PolicyGains() {
    PolicyGains gains;
    gains.kp_per_leg = {80.0f, 80.0f, 80.0f, 0.0f};
    gains.kd_per_leg = {2.0f, 2.0f, 2.0f, 0.8f};
    return gains;
}

}  // namespace s10_policy
