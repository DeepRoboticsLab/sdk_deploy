// The packet quaternion product and rotation-matrix arithmetic below are
// adapted from the vendored Eigen Geometry implementation.
// Copyright (C) 2009 Rohit Garg <rpg.314@gmail.com>
// Copyright (C) 2008-2010 Gael Guennebaud <gael.guennebaud@inria.fr>
// Copyright (C) 2009 Mathieu Gautier <mathieu.gautier@cea.fr>
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. A copy is available at https://mozilla.org/MPL/2.0/.
#pragma once

#include "scalar_functions.hpp"
#include <cmath>

namespace s10_rotation_detail {
// Coefficients use Eigen's x, y, z, w order.
inline Vec4f MultiplyQuaternion(const Vec4f& a, const Vec4f& b) {
    Vec4f result;
#if defined(EIGEN_VECTORIZE_SSE) || defined(EIGEN_VECTORIZE_NEON)
    using namespace Eigen::internal;
    const float signs[4] = {0.f, 0.f, 0.f, -0.f};
    const Packet4f mask = ploadu<Packet4f>(signs);
    const Packet4f left = ploadu<Packet4f>(a.data());
    const Packet4f right = ploadu<Packet4f>(b.data());
    const Packet4f first = pmul(vec4f_swizzle1(left, 1, 2, 0, 2),
                                vec4f_swizzle1(right, 2, 0, 1, 2));
    const Packet4f second = pmul(vec4f_swizzle1(left, 3, 3, 3, 1),
                                 vec4f_swizzle1(right, 0, 1, 2, 1));
    pstoreu<float>(result.data(),
        padd(psub(pmul(left, vec4f_swizzle1(right, 3, 3, 3, 3)),
                   pmul(vec4f_swizzle1(left, 2, 0, 1, 0),
                        vec4f_swizzle1(right, 1, 2, 0, 0))),
             pxor(mask, padd(first, second))));
#else
    result(0) = a(3) * b(0) + a(0) * b(3) + a(1) * b(2) - a(2) * b(1);
    result(1) = a(3) * b(1) + a(1) * b(3) + a(2) * b(0) - a(0) * b(2);
    result(2) = a(3) * b(2) + a(2) * b(3) + a(0) * b(1) - a(1) * b(0);
    result(3) = a(3) * b(3) - a(0) * b(0) - a(1) * b(1) - a(2) * b(2);
#endif
    return result;
}
}

namespace s10_rotation {
inline Mat3f RpyToRm(const Vec3f& rpy) {
    const float sy = std::sin(0.5f * rpy(2));
    const float sp = std::sin(0.5f * rpy(1));
    const float sr = std::sin(0.5f * rpy(0));
    const Vec4f yaw(sy * 0.f, sy * 0.f, sy, std::cos(0.5f * rpy(2)));
    const Vec4f pitch(sp * 0.f, sp, sp * 0.f, std::cos(0.5f * rpy(1)));
    const Vec4f roll(sr, sr * 0.f, sr * 0.f, std::cos(0.5f * rpy(0)));
    const Vec4f q = s10_rotation_detail::MultiplyQuaternion(
        s10_rotation_detail::MultiplyQuaternion(yaw, pitch), roll);
    const float tx = 2.f * q(0);
    const float ty = 2.f * q(1);
    const float tz = 2.f * q(2);
    const float twx = tx * q(3);
    const float twy = ty * q(3);
    const float twz = tz * q(3);
    const float txx = tx * q(0);
    const float txy = ty * q(0);
    const float txz = tz * q(0);
    const float tyy = ty * q(1);
    const float tyz = tz * q(1);
    const float tzz = tz * q(2);
    Mat3f result;
    result(0, 0) = 1.f - (tyy + tzz);
    result(0, 1) = txy - twz;
    result(0, 2) = txz + twy;
    result(1, 0) = txy + twz;
    result(1, 1) = 1.f - (txx + tzz);
    result(1, 2) = tyz - twx;
    result(2, 0) = txz - twy;
    result(2, 1) = tyz + twx;
    result(2, 2) = 1.f - (txx + tyy);
    return result;
}

}  // namespace s10_rotation
