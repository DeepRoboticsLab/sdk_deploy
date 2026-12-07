#include "s10_policy_params.hpp"

namespace s10_params {

void GetPolicyPdGains(float kp_out[16], float kd_out[16]) {
    const float kp_leg[4] = {80.0f, 80.0f, 80.0f, 0.0f};
    const float kd_leg[4] = {2.0f, 2.0f, 2.0f, 0.8f};
    for (int leg = 0; leg < 4; ++leg) {
        for (int j = 0; j < 4; ++j) {
            kp_out[leg * 4 + j] = kp_leg[j];
            kd_out[leg * 4 + j] = kd_leg[j];
        }
    }
}

}  // namespace s10_params
