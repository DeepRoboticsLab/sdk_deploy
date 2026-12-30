#pragma once

#include <cstddef>
#include <memory>
#include <string>

namespace s10::gamepad {
// JSON storage and conversions live in the codec. Keep heartbeat, steering
// and key dispatch independent: only inspect the fields each command uses.
class Items {
    struct Payload;
    std::shared_ptr<const Payload> data_;

public:
    bool Decode(const char* bytes, int size, int& type, int& command);
    bool HasAxes() const;
    void ReadAxes(float& x, float& y, float& yaw) const;
    bool HasKeys() const;
    bool IsKeyArray() const;
    std::size_t KeyCount() const;
    const std::string& Key(std::size_t index) const;
};

std::string Reply(int type, int command, int error, const std::string& message,
                  const std::string& timestamp);
}  // namespace s10::gamepad

#ifndef S10_SEPARATE_ROS
#include "gamepad_codec.ipp"
#endif
