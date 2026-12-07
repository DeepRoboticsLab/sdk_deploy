#pragma once
#include <memory>
#include <string>
#include <vector>

namespace gamepad_json {
struct Items;
struct Packet {
  int type = 0;
  int command = 0;
  std::shared_ptr<const Items> items;
};
bool Parse(const char *data, int length, Packet &packet);
bool HasKeyList(const Packet &packet);
bool ReadKeys(const Packet &packet, std::vector<std::string> &keys);
int ReadAxes(const Packet &packet, float &x, float &y, float &yaw);
std::string Response(int type, int command, int error_code, const std::string &error);
}
