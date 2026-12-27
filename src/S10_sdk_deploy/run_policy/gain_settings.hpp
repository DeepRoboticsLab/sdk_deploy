#pragma once

#include "gains.hpp"

namespace s10 {
// Editable defaults, in order: hip x, hip y, knee, wheel.
inline constexpr PolicyGains default_gains = {
    {80.f, 80.f, 80.f, 0.f},
    {2.f, 2.f, 2.f, 0.8f},
};
}  // namespace s10
