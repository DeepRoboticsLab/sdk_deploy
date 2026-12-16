#pragma once

struct S10PolicyGains {
    float kp[4];  // [hipx, hipy, knee, wheel] replicated across 4 legs
    float kd[4];  // [hipx, hipy, knee, wheel] replicated across 4 legs
};

const S10PolicyGains& GetS10PolicyGains();
