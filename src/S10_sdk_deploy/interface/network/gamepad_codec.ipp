#pragma once

#ifdef S10_SEPARATE_ROS
#define S10_DETAIL_LINKAGE
#else
#define S10_DETAIL_LINKAGE inline
#endif

#include <iostream>
#include "json.hpp"

namespace s10::gamepad {
using nlohmann::json;

struct Items::Payload {
    json items;
};

S10_DETAIL_LINKAGE bool Items::Decode(const char* bytes, int size, int& type, int& command) {
    if (!bytes || size <= 0) return false;
    try {
#if defined(S10_SEPARATE_ROS) && NLOHMANN_JSON_VERSION_MAJOR == 3 && \
    NLOHMANN_JSON_VERSION_MINOR == 11 && NLOHMANN_JSON_VERSION_PATCH == 3
        // The bundled 3.11.3 parser also instantiates an event-filtering
        // callback DOM builder in json::parse. No gamepad packet supplies
        // such a filter. Use its plain, strict DOM parser directly.
        json document;
        auto input = nlohmann::detail::input_adapter(bytes, bytes + size);
        nlohmann::detail::parser<json, decltype(input)> parser(std::move(input));
        nlohmann::detail::json_sax_dom_parser<json> sink(document);
        if (!parser.sax_parse(&sink, true)) return false;
#else
        auto document = json::parse(bytes, bytes + size);
#endif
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

S10_DETAIL_LINKAGE bool Items::HasAxes() const {
    return data_->items.contains("X") && data_->items.contains("Y");
}

S10_DETAIL_LINKAGE void Items::ReadAxes(float& x, float& y, float& yaw) const {
    const auto& items = data_->items;
    if (items["X"].is_number()) x = items["X"].get<float>();
    if (items["Y"].is_number()) y = items["Y"].get<float>();
    if (items.contains("Yaw") && items["Yaw"].is_number()) yaw = items["Yaw"].get<float>();
}

S10_DETAIL_LINKAGE bool Items::HasKeys() const { return data_->items.contains("KeyList"); }
S10_DETAIL_LINKAGE bool Items::IsKeyArray() const { return HasKeys() && data_->items["KeyList"].is_array(); }
S10_DETAIL_LINKAGE std::size_t Items::KeyCount() const { return data_->items["KeyList"].size(); }
S10_DETAIL_LINKAGE const std::string& Items::Key(std::size_t index) const {
    return data_->items["KeyList"][index].get_ref<const std::string&>();
}

S10_DETAIL_LINKAGE std::string Reply(int type, int command, int error, const std::string& message,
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

#undef S10_DETAIL_LINKAGE
