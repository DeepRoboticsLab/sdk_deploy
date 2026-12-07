#pragma once
#include <iosfwd>
#include "common_types.h"

namespace s10_log {
struct VectorView {
    const float *data;
    Eigen::Index size;
};
inline VectorView Vector(const types::Vec3f &value) { return {value.data(), value.size()}; }
inline VectorView Vector(const types::VecXf &value) { return {value.data(), value.size()}; }
std::ostream &operator<<(std::ostream &stream, VectorView value);
}
