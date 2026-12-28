#pragma once

// In a compiled SDK, only gains.cpp depends on the current settings.
#include "gains.hpp"

namespace s10 {
inline const PolicyGains& PolicyDefaults() noexcept { return policy_gains; }
}  // namespace s10
