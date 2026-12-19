#pragma once
#include "json.hpp"
namespace s10 {
bool parseGamepadJson(const char*, int, nlohmann::json&, int&, int&, nlohmann::json&);
}
