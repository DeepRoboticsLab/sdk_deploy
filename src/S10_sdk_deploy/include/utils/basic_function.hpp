#pragma once

#include "common_types.h"
#include "custom_types.h"
#include <cmath>
#include <ctime>

using namespace types;

inline float Deg2Rad(float deg) {
    return deg / 180.f * static_cast<float>(M_PI);
}

inline float Rad2Deg(float rad) {
    return rad / static_cast<float>(M_PI) * 180.f;
}

inline float LimitNumber(float data, float limit) {
    limit = std::fabs(limit);
    if (data > limit) data = limit;
    else if (data < -limit) data = -limit;
    return data;
}

float LimitNumber(float data, float low, float high);
Mat3f RpyToRm(const Vec3f& rpy);

inline float NormalizeAngle(float angle) {
    float result = std::fmod(angle, static_cast<float>(2 * M_PI));
    if (result < 0) {
        result += static_cast<float>(2 * M_PI);
    }
    if (result > static_cast<float>(M_PI)) {
        result -= static_cast<float>(2 * M_PI);
    }
    return result;
}

inline float Sign(const float& i) {
    if (i > 0) {
        return 1.f;
    } else if (i == 0) {
        return 0.f;
    } else {
        return -1.f;
    }
}

double GetTimestampMs();
float GetCubicSplinePos(float x0, float v0, float xf, float vf, float t, float T);
float GetCubicSplineVel(float x0, float v0, float xf, float vf, float t, float T);
