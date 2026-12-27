#include "gamepad_packet.hpp"

#include "json.hpp"

namespace s10::gamepad {
std::string Reply(int type, int command, int error, const std::string& message,
                  const std::string& timestamp) {
    nlohmann::json document;
    auto& root = document["PatrolDevice"];
    root["Type"] = type;
    root["Command"] = command;
    root["Time"] = timestamp;
    auto& items = root["Items"];
    items["ErrorCode"] = error;
    if (!message.empty()) items["ErrorMessage"] = message;
    return document.dump();
}
}  // namespace s10::gamepad
