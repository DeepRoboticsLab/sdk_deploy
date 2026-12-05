#include "gamepad_json.h"
#include "json.hpp"
#include <iostream>

namespace gamepad_json {
using json = nlohmann::json;
struct Items { json value; };

bool Parse(const char *data, int length, Packet &packet) {
  if (!data || length == 0) return false;
  try {
    auto document = json::parse(data, data + length);
    if (!document.is_object() || !document.contains("PatrolDevice"))
      throw std::runtime_error("No PatrolDevice");
    auto &root = document["PatrolDevice"];
    if (!root.is_object()) throw std::runtime_error("PatrolDevice not object");
    if (!root.contains("Items")) throw std::runtime_error("No Items");
    if (!root.contains("Type") || !root.contains("Command"))
      throw std::runtime_error("No Type/Command");
    if (!root["Type"].is_number_integer() || !root["Command"].is_number_integer())
      throw std::runtime_error("Type/Command not Int");
    packet.type = root["Type"].get<int>();
    packet.command = root["Command"].get<int>();
    packet.items = std::make_shared<Items>(Items{std::move(root["Items"])});
    return true;
  } catch (const json::parse_error &e) {
    std::cerr << "JSON Parse Error: " << e.what() << std::endl;
  } catch (const std::exception &e) {
    std::cerr << "JSON Logic Error: " << e.what() << std::endl;
  }
  return false;
}
bool HasKeyList(const Packet &packet) { return packet.items->value.contains("KeyList"); }
bool ReadKeys(const Packet &packet, std::vector<std::string> &keys) {
  const auto &items = packet.items->value;
  if (!items.contains("KeyList") || !items["KeyList"].is_array()) return false;
  for (const auto &key : items["KeyList"]) keys.push_back(key.get<std::string>());
  return true;
}
int ReadAxes(const Packet &packet, float &x, float &y, float &yaw) {
  const auto &items = packet.items->value;
  if (!items.contains("X") || !items.contains("Y")) return 2;
  try {
    if (items["X"].is_number()) x = items["X"].get<float>();
    if (items["Y"].is_number()) y = items["Y"].get<float>();
    if (items.contains("Yaw") && items["Yaw"].is_number()) yaw = items["Yaw"].get<float>();
  } catch (const std::exception &) { return 3; }
  return 0;
}
}
