#include <iostream>
#include "s10_json.hpp"
using json = nlohmann::json;
bool s10::parseGamepadJson(const char* buf, int len, json& document, int& type, int& command, json& items) {
    if (!buf || len == 0) return false;

    try {
        document = json::parse(buf, buf + len);

        if (!document.is_object() || !document.contains("PatrolDevice"))
            throw std::runtime_error("No PatrolDevice");

        json& root = document["PatrolDevice"];
        if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");

        if (!root.contains("Items")) throw std::runtime_error("No Items");

        items = root["Items"];

        if (!root.contains("Type") || !root.contains("Command")) throw std::runtime_error("No Type/Command");

        if (!root["Type"].is_number_integer() || !root["Command"].is_number_integer())
            throw std::runtime_error("Type/Command not Int");

        type = root["Type"].get<int>();
        command = root["Command"].get<int>();

    } catch (const json::parse_error& e) {
        std::cerr << "JSON Parse Error: " << e.what() << std::endl;
        return false;
    } catch (const std::exception& e) {
        std::cerr << "JSON Logic Error: " << e.what() << std::endl;
        return false;
    }
    return true;
}
