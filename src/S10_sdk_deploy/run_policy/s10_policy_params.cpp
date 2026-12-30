#include "s10_policy_params.hpp"

namespace s10_policy {

const PolicyGainParams& GetS10PolicyGainParams() {
    static const PolicyGainParams kParams{
        /* kp (hipx, hipy, knee, wheel) = */ {80.0f, 80.0f, 80.0f, 0.0f},
        /* kd (hipx, hipy, knee, wheel) = */ {2.0f, 2.0f, 2.0f, 0.8f},
    };
    return kParams;
}

}  // namespace s10_policy
