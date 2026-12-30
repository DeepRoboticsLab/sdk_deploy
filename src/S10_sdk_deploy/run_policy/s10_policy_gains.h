#pragma once

struct S10PolicyGains {
    float kp[4];
    float kd[4];
};

const S10PolicyGains& GetS10PolicyGains();
