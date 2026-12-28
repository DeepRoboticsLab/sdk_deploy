#pragma once

// Direct header-only users read the editable policy settings.
#include "../../../run_policy/gain_settings.hpp"

namespace s10 {
inline const PolicyGains& PolicyDefaults() noexcept { return default_gains; }
}  // namespace s10
