#include "common_types.h"
using namespace types;
#include "user_command_interface.h"
using namespace interface;
#include "gamepad_interface.hpp"
#include "s10_policy_runner.hpp"
#include <cassert>
#include <iostream>
int main() {
    GamepadInterface pad(RobotName::S10);
    MotionStateFeedback feedback;
    feedback.UpdateCurrentState(RobotMotionState::WaitingForStand);
    pad.SetMotionStateFeedback(&feedback);
    auto send = [&](std::string body) {
        DataInfo packet{};
        packet.ip = "127.0.0.1";
        packet.buffer = body.data();
        packet.len = body.size();
        std::string response;
        return pad.ParseData(packet, response);
    };
    assert(!send("{"));
    assert(!send(R"({"PatrolDevice":{"Type":1.1,"Command":2,"Items":{}}})"));
    assert(send(R"({"PatrolDevice":{"Type":1048577,"Command":1048578,"Items":{"X":0.25,"Y":-0.125,"Yaw":0.5}}})"));
    auto cmd = pad.GetUserCommand();
    assert(cmd->forward_vel_scale==0.25f && cmd->side_vel_scale==-0.125f && cmd->turnning_vel_scale==0.5f);
    assert(send(R"({"PatrolDevice":{"Type":1048581,"Command":1048578,"Items":{"KeyList":["G12_KEY_C"]}}})"));
    assert(cmd->target_mode == uint8_t(RobotMotionState::StandingUp));
    S10PolicyRunner runner("test", "policy/policy.onnx");
    runner.OnEnter();
    RobotBasicState state;
    UserCommand input{};
    RobotAction out;
    for (int i=0; i<=150; ++i) out=runner.getRobotAction(state,input);
    std::cout << out.kp.transpose() << "\n" << out.kd.transpose() << "\n";
    for(int i=0;i<16;++i) {
        assert(out.kp[i] == (i%4 == 3 ? 0.f : 81.f));
        assert(out.kd[i] == (i%4 == 3 ? .8f : 2.1f));
    }
}
