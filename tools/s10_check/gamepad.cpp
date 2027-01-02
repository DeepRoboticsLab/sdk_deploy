// Parse in-memory requests only. No UdpServer, ROS graph or robot is started.
#include <climits>
#include <cstring>
#include <stdexcept>
#include "common_types.h"
using namespace types;
#include "user_command_interface.h"
using interface::UserCommandInterface;
#include "gamepad_interface.hpp"
#include "keyboard_interface.hpp"

static void require(bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
}

// Use the pre-optimization JSON writer as the oracle. Only the timestamp
// value varies, so check its shape before substituting it into the oracle.
static void check_response(const std::string& response, int type, int command,
                           int status, const std::string& error = {}) {
    const auto decoded = json::parse(response);
    const auto& time = decoded.at("PatrolDevice").at("Time").get_ref<const std::string&>();
    constexpr char layout[] = "####-##-## ##:##:##.###";
    require(time.size() == sizeof(layout) - 1, "timestamp length");
    for (size_t i = 0; i < time.size(); ++i) {
        require(layout[i] == '#' ? time[i] >= '0' && time[i] <= '9' : time[i] == layout[i],
                "timestamp format");
    }
    json expected;
    auto& body = expected["PatrolDevice"];
    body["Type"] = type;
    body["Command"] = command;
    body["Time"] = time;
    body["Items"]["ErrorCode"] = status;
    if (!error.empty()) body["Items"]["ErrorMessage"] = error;
    require(response == expected.dump(), "gamepad reply differs from original wire bytes");
}

static void check_keyboard() {
    const char names[] = "wsadqe";
    interface::VelocityKeys keys;
    for (int mask = 0; mask < 64; ++mask) {
        keys.clear();
        for (int i = 0; i < 6; ++i) {
            if (mask & (1 << i)) keys.press(names[i], 10.0);
        }
        keys.press('?', 15.0);
        require(!keys.held('?'), "unexpected velocity key");
        keys.expire(510.0);
        for (int i = 0; i < 6; ++i)
            require(keys.held(names[i]) == bool(mask & (1 << i)), "held-key combination");
        keys.press('q', 510.0);
        keys.expire(510.01);
        for (char key : names) require(keys.held(key) == (key == 'q'), "timeout and repeat");
        keys.expire(1010.01);
        require(!keys.held('q'), "release after repeat");
    }
    std::cout << "PASS: 64 keyboard combinations, timeouts, refresh, unknown input\n";
}

int main() try {
    check_keyboard();
    MotionStateFeedback feedback;
    GamepadInterface pad(RobotName::S10);
    pad.SetMotionStateFeedback(&feedback);
    // RecvLoop uses the original UDP buffer as the destination as well.
    std::string body(128, 'a'), frame;
    NetInfo sender{};
    sender.fromType = FromType::user;
    pad.PackingHeaderWithData(body, frame, 173, sender);
    int id = 0;
    FromType from{};
    require(pad.ParseHeader(frame.data(), static_cast<int>(frame.size()), id, frame.data(), from),
            "in-place UDP frame");
    require(id == 173 && from == FromType::user && frame.compare(0, body.size(), body) == 0,
            "in-place UDP body");
    std::cout << "PASS: in-place UDP frame unpacking\n";
    auto parse = [&](const std::string &body, bool expected = true) {
        DataInfo data{};
        data.fromType = FromType::user;
        data.ip = "offline";
        data.buffer = body.data();
        data.len = static_cast<ssize_t>(body.size());
        std::string response;
        require(pad.ParseData(data, response) == expected, "unexpected ParseData status");
        return response;
    };
    const auto *cmd = pad.GetUserCommand();
    auto axes_ok = [&] {
        return cmd->forward_vel_scale == .25f && cmd->side_vel_scale == -.5f &&
               cmd->turnning_vel_scale == .125f;
    };
    auto steer = parse(R"({"PatrolDevice":{"Type":1048577,"Command":1048578,"Items":{"X":0.25,"Y":-0.5,"Yaw":0.125}}})");
    require(steer.empty(), "steer success should return no reply");
    require(axes_ok(), "steer scales");
    feedback.UpdateCurrentState(RobotMotionState::StandingUp);
    auto key = parse(R"({"PatrolDevice":{"Type":1048581,"Command":1048578,"Items":{"KeyList":["G12_KEY_A"]}}})");
    check_response(key, 1048581, 1048578, 0);
    require(cmd->target_mode == RobotMotionState::RLControlMode, "key A");
    feedback.UpdateCurrentState(RobotMotionState::RLControlMode);
    key = parse(R"({"PatrolDevice":{"Type":1048581,"Command":1048578,"Items":{"KeyList":["G12_KEY_D"]}}})");
    check_response(key, 1048581, 1048578, 0);
    require(cmd->target_mode == RobotMotionState::JointDamping, "key D");

    auto missing = parse(R"({"PatrolDevice":{"Type":1048577,"Command":1048578,"Items":{"X":1}}})");
    check_response(missing, 1048577, 1048578, 2, "Missing fields");
    check_response(parse(R"({"PatrolDevice":{"Type":1048676,"Command":5,"Items":{}}})"),
                   1048676, 5, 0);
    check_response(parse(R"({"PatrolDevice":{"Type":1048581,"Command":99,"Items":{}}})"),
                   1048581, 99, 1, "Unknown command");
    check_response(parse(R"({"PatrolDevice":{"Type":-2147483648,"Command":-2147483648,"Items":{}}})"),
                   INT_MIN, INT_MIN, 1, "Unknown command");
    check_response(parse(R"({"PatrolDevice":{"Type":2147483647,"Command":2147483647,"Items":{}}})"),
                   INT_MAX, INT_MAX, 1, "Unknown command");
    require(parse("", false) == "JSON format parsing failed", "empty payload accepted");
    require(parse(R"({"PatrolDevice":{"Type":1048676,"Command":5,"Items":{}}}x)", false)
            == "JSON format parsing failed", "trailing data accepted");
    require(axes_ok() && cmd->target_mode == RobotMotionState::JointDamping,
            "invalid payload altered command");
    std::cout << "PASS: gamepad steer, A/D keys, reply codes, missing Y and empty payload\n";
    std::cout << "PASS: byte-exact gamepad replies, time format, heartbeat, unknown command, "
                 "signed limits and strict JSON input\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
}
