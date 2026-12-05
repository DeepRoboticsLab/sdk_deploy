#include "common_types.h"
using namespace types;
#include "user_command_interface.h"
using namespace interface;
#include "gamepad_interface.hpp"
#include "motion_state_feedback.hpp"
#include <iomanip>

std::string Hex(const std::string &s) {
  const char *digits = "0123456789abcdef";
  std::string out;
  for (unsigned char c : s) { out += digits[c >> 4]; out += digits[c & 15]; }
  return out;
}
int main() {
  GamepadInterface command(types::RobotName::S10);
  MotionStateFeedback feedback;
  command.SetMotionStateFeedback(&feedback);
  std::string line;
  while (std::getline(std::cin, line)) {
    auto split = line.find('|'), second = line.find('|', split + 1);
    feedback.UpdateCurrentState(std::stoi(line.substr(0, split)));
    std::string payload = line.substr(second + 1);
    types::DataInfo data;
    data.ip = line.substr(split + 1, second - split - 1);
    data.port = 12345; data.fromType = types::FromType::user;
    data.buffer = payload.data(); data.len = payload.size();
    std::string response, exception;
    bool result = false;
    try { result = command.ParseData(data, response); }
    catch (const std::exception &e) { exception = e.what(); }
    auto *state = command.GetUserCommand();
    std::string frame;
    command.PackingHeaderWithData(payload, frame, 4097, data);
    int frame_len = command.ParseHeader(frame.data(), frame.size());
    std::cout << "RESULT|" << result << '|' << std::hexfloat
      << state->forward_vel_scale << '|' << state->side_vel_scale << '|'
      << state->turnning_vel_scale << '|' << int(state->target_mode) << '|'
      << Hex(response) << '|' << Hex(exception) << '|' << frame_len << '|'
      << Hex(frame) << std::endl;
  }
}
