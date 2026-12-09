/**
 * @file basic_function.hpp
 * @brief basic function
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once
#include <cmath>
#include <cstdio>
#include <ctime>

#include "common_types.h"
#include "custom_types.h"

using namespace types;

inline float Deg2Rad(float deg){
    return deg /180.f * M_PI;
}

inline float Rad2Deg(float rad){
    return rad / M_PI * 180.;
}

inline float LimitNumber(float data, float limit){
    limit = fabs(limit);
    if(data > limit) data = limit;
    else if(data < -limit) data = -limit;
    return data;
}

inline float LimitNumber(float data, float low, float high){
    if(low > high){
        std::fprintf(stderr, "error limit range\n");
        return data;
    }
    if(data > high) return high;
    if(data < low) return low;
    return data;
}

inline Mat3f RpyToRm(const Vec3f &rpy){
    const float hz = rpy(2) / 2.0f, hy = rpy(1) / 2.0f, hx = rpy(0) / 2.0f;
    const float sz = std::sin(hz), cz = std::cos(hz);
    const float sy = std::sin(hy), cy = std::cos(hy);
    const float sx = std::sin(hx), cx = std::cos(hx);
    // q_zy = AngleAxisf(yaw, Z) * AngleAxisf(pitch, Y)
    const float w1 = cz * cy;
    const float x1 = -(sz * sy);
    const float y1 = cz * sy;
    const float z1 = sz * cy;
    // q = q_zy * AngleAxisf(roll, X)
    const float qw = w1 * cx - x1 * sx;
    const float qx = w1 * sx + x1 * cx;
    const float qy = y1 * cx + z1 * sx;
    const float qz = z1 * cx - y1 * sx;

    const float tx = 2.0f * qx, ty = 2.0f * qy, tz = 2.0f * qz;
    const float twx = tx * qw, twy = ty * qw, twz = tz * qw;
    const float txx = tx * qx, txy = ty * qx, txz = tz * qx;
    const float tyy = ty * qy, tyz = tz * qy, tzz = tz * qz;

    Mat3f rotation;
    rotation(0, 0) = 1.0f - (tyy + tzz);
    rotation(0, 1) = txy - twz;
    rotation(0, 2) = txz + twy;
    rotation(1, 0) = txy + twz;
    rotation(1, 1) = 1.0f - (txx + tzz);
    rotation(1, 2) = tyz - twx;
    rotation(2, 0) = txz - twy;
    rotation(2, 1) = tyz + twx;
    rotation(2, 2) = 1.0f - (txx + tyy);
    return rotation;
}

inline VecXf RepeatVec4(const Vec4f &value){
    VecXf result(16);
    for (int leg = 0; leg < 4; ++leg) {
        for (int joint = 0; joint < 4; ++joint) {
            result(leg * 4 + joint) = value(joint);
        }
    }
    return result;
}

inline float NormalizeAngle(float angle) {
    float result = std::fmod(angle, 2 * M_PI);
    if (result < 0) {
        result += 2 * M_PI;
    }
    if (result > M_PI) {
        result -= 2 * M_PI;
    }
    return result;
}

inline float Sign(const float &i){
    if (i > 0) {
        return 1.;
    } else if (i == 0) {
        return 0.;
    } else {
        return -1.;
    }
}

inline  double GetTimestampMs(){
    static timespec startup_timestamp;
    timespec now_timestamp;
    if (startup_timestamp.tv_sec + startup_timestamp.tv_nsec == 0) {
        clock_gettime(CLOCK_MONOTONIC,&startup_timestamp);
    }
    clock_gettime(CLOCK_MONOTONIC,&now_timestamp);
    return (now_timestamp.tv_sec-startup_timestamp.tv_sec)*1e3 + (now_timestamp.tv_nsec-startup_timestamp.tv_nsec)/1e6;
}

inline float GetCubicSplinePos(float x0, float v0, float xf, float vf, float t, float T){
        if(t >= T) return xf;
        float a, b, c, d;
        d = x0;
        c = v0;
        a = (vf*T - 2*xf + v0*T + 2*x0) / pow(T, 3);
        b = (3*xf - vf*T - 2*v0*T - 3*x0) / pow(T, 2);
        return a*pow(t, 3)+b*pow(t, 2)+c*t+d;
}

inline float GetCubicSplineVel(float x0, float v0, float xf, float vf, float t, float T){
    if(t >= T) return 0;
    float a, b, c;
    c = v0;
    a = (vf*T - 2*xf + v0*T + 2*x0) / pow(T, 3);
    b = (3*xf - vf*T - 2*v0*T - 3*x0) / pow(T, 2);
    return 3.*a*pow(t, 2) + 2.*b*t + c;
}
