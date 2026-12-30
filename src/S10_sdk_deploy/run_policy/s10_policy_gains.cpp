#include "s10_policy_gains.h"

const S10PolicyGains& GetS10PolicyGains() {
    static const S10PolicyGains kGains = {
        {80.0f, 80.0f, 80.0f, 0.0f},
        {2.0f, 2.0f, 2.0f, 0.8f},
    };
    return kGains;
}
