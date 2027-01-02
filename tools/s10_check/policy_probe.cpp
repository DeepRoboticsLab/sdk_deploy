// Offline only. This binary does not link to ROS, initialize DDS or open any device.
#include <cmath>
#include <fstream>
#include <limits.h>
#include <unordered_map>
#include <unistd.h>
#include "s10_policy_runner.hpp"

int main(int argc, char **argv) {
    if (argc != 3) return 2;
    std::ofstream trace(argv[2], std::ios::binary);
    trace.exceptions(std::ios::failbit | std::ios::badbit);
    S10PolicyRunner runner("s10_check", argv[1]);
    if (runner.generate_permutation({"a", "b", "a"}, {"b", "a", "c"}, -1)
        != std::vector<int>{1, 2, -1}) return 4;
    runner.OnEnter();

    types::RobotBasicState state;
    const float pose[16] = {
        .05f, -.35f, .65f, 0, -.05f, -.35f, .65f, 0,
        .05f,  .35f,-.65f, 0, -.05f,  .35f,-.65f, 0
    };
    for (int step = 0; step < 200; ++step) {
        const float t = step * 0.02f;
        types::UserCommand command{};
        command.forward_vel_scale = .3f * std::sin(t);
        command.side_vel_scale = .15f * std::sin(2 * t);
        command.turnning_vel_scale = -.2f * std::sin(3 * t);
        state.base_omega << .02f * std::sin(t), .03f * std::sin(3 * t), .05f * std::cos(t);
        for (int j = 0; j < 16; ++j) {
            state.joint_pos[j] = pose[j] + .03f * std::sin(t + j);
            state.joint_vel[j] = .03f * std::cos(t + j);
        }

        const auto action = runner.getRobotAction(state, command);
        for (const auto *v : {&action.kp, &action.kd, &action.goal_joint_pos,
                              &action.goal_joint_vel, &action.tau_ff}) {
            if (v->size() != 16 || !v->allFinite()) return 3;
            trace.write(reinterpret_cast<const char *>(v->data()), v->size() * sizeof(float));
        }
    }
    trace.close();
}
