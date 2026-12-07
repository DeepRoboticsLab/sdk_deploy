#include "gamepad_json.h"
#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace gamepad_json {
std::string Response(int type, int command, int error_code, const std::string &error) {
  auto now = std::chrono::system_clock::now();
  std::time_t current_time = std::chrono::system_clock::to_time_t(now);
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
  std::stringstream timestamp;
  timestamp << std::put_time(std::localtime(&current_time), "%Y-%m-%d %H:%M:%S")
            << "." << std::setw(3) << std::setfill('0') << ms.count();
  // All error descriptions are fixed SDK literals. Escape the JSON control
  // characters directly so this small fixed response does not instantiate a
  // general-purpose DOM serializer in every clean build.
  auto append_quote = [](std::string &out, const std::string &value) {
    out.push_back('"');
    const char *digits = "0123456789abcdef";
    for (unsigned char c : value) {
      switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
          if (c < 0x20) { out += "\\u00"; out += digits[c >> 4]; out += digits[c & 15]; }
          else out += static_cast<char>(c);
      }
    }
    out.push_back('"');
  };
  std::string result = "{\"PatrolDevice\":{\"Command\":";
  result += std::to_string(command);
  result += ",\"Items\":{\"ErrorCode\":";
  result += std::to_string(error_code);
  if (!error.empty()) {
    result += ",\"ErrorMessage\":";
    append_quote(result, error);
  }
  result += "},\"Time\":";
  append_quote(result, timestamp.str());
  result += ",\"Type\":";
  result += std::to_string(type);
  result += "}}";
  return result;
}
}
