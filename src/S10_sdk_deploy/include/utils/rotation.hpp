#pragma once

#include "common_types.h"
#include <Eigen/Geometry>

inline types::Mat3f RpyToRm(const types::Vec3f& rpy){
    Eigen::AngleAxisf yawAngle(rpy(2), types::Vec3f::UnitZ());
    Eigen::AngleAxisf pitchAngle(rpy(1), types::Vec3f::UnitY());
    Eigen::AngleAxisf rollAngle(rpy(0), types::Vec3f::UnitX());
    Eigen::Quaternion<float> q = yawAngle*pitchAngle*rollAngle;
    return q.matrix();
}
