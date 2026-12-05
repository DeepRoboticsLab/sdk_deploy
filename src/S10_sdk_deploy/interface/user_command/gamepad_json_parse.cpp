#include "gamepad_json.h"
#include "../../third_party/rapidjson/include/rapidjson/document.h"
#include "../../third_party/rapidjson/include/rapidjson/error/en.h"
#include <cstring>
#include <iostream>
#include <stdexcept>

namespace gamepad_json {
struct Items {
  rapidjson::Document document;
  const rapidjson::Value *value = nullptr;
};
namespace {
// nlohmann::json keeps the last occurrence of duplicate keys. RapidJSON retains
// every occurrence, so select the last without changing the input document.
const rapidjson::Value *Last(const rapidjson::Value &object, const char *name) {
  if (!object.IsObject()) return nullptr;
  const auto length = std::strlen(name);
  const rapidjson::Value *result = nullptr;
  for (auto it = object.MemberBegin(); it != object.MemberEnd(); ++it) {
    if (it->name.GetStringLength() == length &&
        std::memcmp(it->name.GetString(), name, length) == 0)
      result = &it->value;
  }
  return result;
}
bool Integer(const rapidjson::Value *value) {
  return value && (value->IsInt64() || value->IsUint64());
}
int AsInteger(const rapidjson::Value &value) {
  return value.IsUint64() ? static_cast<int>(value.GetUint64())
                          : static_cast<int>(value.GetInt64());
}
float AsFloat(const rapidjson::Value &value) {
  // Keep direct integer-to-float conversion to avoid double rounding.
  if (value.IsUint64()) return static_cast<float>(value.GetUint64());
  if (value.IsInt64()) return static_cast<float>(value.GetInt64());
  return static_cast<float>(value.GetDouble());
}
const char *TypeName(const rapidjson::Value &value) {
  if (value.IsNumber()) return "number";
  if (value.IsBool()) return "boolean";
  if (value.IsArray()) return "array";
  if (value.IsObject()) return "object";
  return "null";
}
}

bool Parse(const char *data, int length, Packet &packet) {
  if (!data || length <= 0) return false;
  // The UTF-8 stream consumes a partial BOM. Reject it before parsing so a
  // malformed prefix cannot turn into an otherwise valid command.
  if (static_cast<unsigned char>(data[0]) == 0xef &&
      (length < 3 || static_cast<unsigned char>(data[1]) != 0xbb ||
       static_cast<unsigned char>(data[2]) != 0xbf)) return false;
  try {
    auto parsed = std::make_shared<Items>();
    // Strict UTF-8, correctly rounded doubles and an explicit parsing stack.
    // No comments, trailing commas, NaN/Inf or stop-after-first-value mode.
    constexpr unsigned flags = rapidjson::kParseValidateEncodingFlag |
        rapidjson::kParseFullPrecisionFlag | rapidjson::kParseIterativeFlag;
    parsed->document.Parse<flags>(data, static_cast<size_t>(length));
    if (parsed->document.HasParseError()) {
      std::cerr << "JSON Parse Error: "
                << rapidjson::GetParseError_En(parsed->document.GetParseError())
                << " at byte " << parsed->document.GetErrorOffset() << std::endl;
      return false;
    }
    const auto *root = Last(parsed->document, "PatrolDevice");
    if (!root) throw std::runtime_error("No PatrolDevice");
    if (!root->IsObject()) throw std::runtime_error("PatrolDevice not object");
    parsed->value = Last(*root, "Items");
    if (!parsed->value) throw std::runtime_error("No Items");
    const auto *type = Last(*root, "Type");
    const auto *command = Last(*root, "Command");
    if (!type || !command) throw std::runtime_error("No Type/Command");
    if (!Integer(type) || !Integer(command)) throw std::runtime_error("Type/Command not Int");
    packet.type = AsInteger(*type);
    packet.command = AsInteger(*command);
    packet.items = std::move(parsed);
    return true;
  } catch (const std::exception &e) {
    std::cerr << "JSON Logic Error: " << e.what() << std::endl;
  }
  return false;
}
bool HasKeyList(const Packet &packet) {
  return Last(*packet.items->value, "KeyList") != nullptr;
}
bool ReadKeys(const Packet &packet, std::vector<std::string> &keys) {
  const auto *list = Last(*packet.items->value, "KeyList");
  if (!list || !list->IsArray()) return false;
  for (const auto &key : list->GetArray()) {
    if (!key.IsString())
      throw std::runtime_error(std::string("[json.exception.type_error.302] type must be string, but is ") + TypeName(key));
    keys.emplace_back(key.GetString(), key.GetStringLength());
  }
  return true;
}
int ReadAxes(const Packet &packet, float &x, float &y, float &yaw) {
  const auto &items = *packet.items->value;
  const auto *vx = Last(items, "X"), *vy = Last(items, "Y");
  if (!vx || !vy) return 2;
  if (vx->IsNumber()) x = AsFloat(*vx);
  if (vy->IsNumber()) y = AsFloat(*vy);
  const auto *vz = Last(items, "Yaw");
  if (vz && vz->IsNumber()) yaw = AsFloat(*vz);
  return 0;
}
}
