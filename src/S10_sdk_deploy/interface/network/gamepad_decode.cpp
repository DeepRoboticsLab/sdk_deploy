#include "gamepad_packet.hpp"

#include <iostream>
#include "json.hpp"

namespace s10::gamepad {
using nlohmann::json;

struct Items::Payload {
    json items;
};

bool Items::Decode(const char* bytes, int size, int& type, int& command) {
    if (!bytes || size <= 0) return false;
    try {
        auto document = json::parse(bytes, bytes + size);
        if (!document.is_object() || !document.contains("PatrolDevice"))
            throw std::runtime_error("No PatrolDevice");
        auto& root = document["PatrolDevice"];
        if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");
        if (!root.contains("Items")) throw std::runtime_error("No Items");
        if (!root.contains("Type") || !root.contains("Command"))
            throw std::runtime_error("No Type/Command");
        if (!root["Type"].is_number_integer() || !root["Command"].is_number_integer())
            throw std::runtime_error("Type/Command not Int");
        type = root["Type"].get<int>();
        command = root["Command"].get<int>();
        data_ = std::make_shared<Payload>(Payload{std::move(root["Items"])});
        return true;
    } catch (const json::parse_error& ex) {
        std::cerr << "JSON Parse Error: " << ex.what() << std::endl;
    } catch (const std::exception& ex) {
        std::cerr << "JSON Logic Error: " << ex.what() << std::endl;
    }
    return false;
}

bool Items::HasAxes() const {
    return data_->items.contains("X") && data_->items.contains("Y");
}

void Items::ReadAxes(float& x, float& y, float& yaw) const {
    const auto& items = data_->items;
    if (items["X"].is_number()) x = items["X"].get<float>();
    if (items["Y"].is_number()) y = items["Y"].get<float>();
    if (items.contains("Yaw") && items["Yaw"].is_number()) yaw = items["Yaw"].get<float>();
}

bool Items::HasKeys() const { return data_->items.contains("KeyList"); }
bool Items::IsKeyArray() const { return HasKeys() && data_->items["KeyList"].is_array(); }
std::size_t Items::KeyCount() const { return data_->items["KeyList"].size(); }
const std::string& Items::Key(std::size_t index) const {
    return data_->items["KeyList"][index].get_ref<const std::string&>();
}
}  // namespace s10::gamepad
