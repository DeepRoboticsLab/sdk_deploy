#include "basic_function.hpp"
#include <cmath>
#include <iostream>

float LimitNumber(float data, float low, float high) {
    if (low > high) {
        std::cerr << "error limit range" << std::endl;
        return data;
    }
    if (data > high) return high;
    if (data < low) return low;
    return data;
}

Mat3f RpyToRm(const Vec3f& rpy) {
    const float cr = std::cos(rpy(0)), sr = std::sin(rpy(0));
    const float cp = std::cos(rpy(1)), sp = std::sin(rpy(1));
    const float cy = std::cos(rpy(2)), sy = std::sin(rpy(2));
    Mat3f rm;
    rm(0, 0) = cy * cp;
    rm(0, 1) = cy * sp * sr - sy * cr;
    rm(0, 2) = cy * sp * cr + sy * sr;
    rm(1, 0) = sy * cp;
    rm(1, 1) = sy * sp * sr + cy * cr;
    rm(1, 2) = sy * sp * cr - cy * sr;
    rm(2, 0) = -sp;
    rm(2, 1) = cp * sr;
    rm(2, 2) = cp * cr;
    return rm;
}

double GetTimestampMs() {
    static timespec startup_timestamp{0, 0};
    timespec now_timestamp{0, 0};
    if (startup_timestamp.tv_sec + startup_timestamp.tv_nsec == 0) {
        clock_gettime(CLOCK_MONOTONIC, &startup_timestamp);
    }
    clock_gettime(CLOCK_MONOTONIC, &now_timestamp);
    return (now_timestamp.tv_sec - startup_timestamp.tv_sec) * 1e3 +
           (now_timestamp.tv_nsec - startup_timestamp.tv_nsec) / 1e6;
}

float GetCubicSplinePos(float x0, float v0, float xf, float vf, float t, float T) {
    if (t >= T) return xf;
    float d = x0;
    float c = v0;
    float T2 = T * T;
    float T3 = T2 * T;
    float a = (vf * T - 2.f * xf + v0 * T + 2.f * x0) / T3;
    float b = (3.f * xf - vf * T - 2.f * v0 * T - 3.f * x0) / T2;
    return ((a * t + b) * t + c) * t + d;
}

float GetCubicSplineVel(float x0, float v0, float xf, float vf, float t, float T) {
    if (t >= T) return 0.f;
    float c = v0;
    float T2 = T * T;
    float T3 = T2 * T;
    float a = (vf * T - 2.f * xf + v0 * T + 2.f * x0) / T3;
    float b = (3.f * xf - vf * T - 2.f * v0 * T - 3.f * x0) / T2;
    return (3.f * a * t + 2.f * b) * t + c;
}
