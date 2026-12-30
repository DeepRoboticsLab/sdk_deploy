#include "s10_policy_gains.hpp"

namespace s10_policy_gains {
Gains default_gains() noexcept {
    return {{80.0f, 80.0f, 80.0f, 0.0f}, {2.0f, 2.0f, 2.0f, 0.8f}};
}
}  // namespace s10_policy_gains
