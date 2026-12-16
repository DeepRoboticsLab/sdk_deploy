#pragma once

// Lightweight math helpers using GCC/Clang builtins to avoid GCC 13 C++17
// <cmath>'s ~10,000-line <bits/specfun.h> parse overhead (~75ms/TU on x86,
// ~400ms+/TU on RK3588), while remaining 100% conflict-free with <cmath>.

#if defined(__GNUC__) || defined(__clang__)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef INFINITY
#define INFINITY (__builtin_inff())
#endif

namespace s10_math {
inline float sqrt(float x) noexcept { return __builtin_sqrtf(x); }
inline double sqrt(double x) noexcept { return __builtin_sqrt(x); }
inline float sin(float x) noexcept { return __builtin_sinf(x); }
inline double sin(double x) noexcept { return __builtin_sin(x); }
inline float cos(float x) noexcept { return __builtin_cosf(x); }
inline double cos(double x) noexcept { return __builtin_cos(x); }
inline float acos(float x) noexcept { return __builtin_acosf(x); }
inline double acos(double x) noexcept { return __builtin_acos(x); }
inline float fabs(float x) noexcept { return __builtin_fabsf(x); }
inline double fabs(double x) noexcept { return __builtin_fabs(x); }
inline double fmod(double x, double y) noexcept { return __builtin_fmod(x, y); }
inline double pow(double x, double y) noexcept { return __builtin_pow(x, y); }
inline bool is_nan(float x) noexcept { return __builtin_isnan(x); }
inline bool is_nan(double x) noexcept { return __builtin_isnan(x); }
inline bool is_finite(float x) noexcept { return __builtin_isfinite(x); }
inline bool is_finite(double x) noexcept { return __builtin_isfinite(x); }
}  // namespace s10_math

#else

#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace s10_math {
using std::acos;
using std::cos;
using std::fabs;
using std::fmod;
using std::pow;
using std::sin;
using std::sqrt;
inline bool is_nan(float x) noexcept { return std::isnan(x); }
inline bool is_nan(double x) noexcept { return std::isnan(x); }
inline bool is_finite(float x) noexcept { return std::isfinite(x); }
inline bool is_finite(double x) noexcept { return std::isfinite(x); }
}  // namespace s10_math

#endif
