#pragma once
#include "custom_types.h"
#include <cstring>
#include <string>

namespace interface_key_detail {
inline types::KeyCode G12(const std::string& key) {
    if (key.size() != 9 || std::memcmp(key.data(), "G12_KEY_", 8) != 0)
        return types::KeyCode::UNKNOWN;
    switch (key[8]) {
        case 'C': return types::KeyCode::L1;
        case 'A': return types::KeyCode::L2;
        case 'B': return types::KeyCode::R1;
        case 'D': return types::KeyCode::R2;
        default: return types::KeyCode::UNKNOWN;
    }
}
inline types::KeyCode Dds(const std::string& key) {
    if (key.size() == 9) return G12(key);
    if (key.size() != 10 || std::memcmp(key.data(), "G20_KEY_", 8) != 0)
        return types::KeyCode::UNKNOWN;
    if (key[8] == 'L') {
        if (key[9] == '1') return types::KeyCode::L1;
        if (key[9] == '2') return types::KeyCode::L2;
    } else if (key[8] == 'R') {
        if (key[9] == '1') return types::KeyCode::R1;
        if (key[9] == '2') return types::KeyCode::R2;
    }
    return types::KeyCode::UNKNOWN;
}
}
