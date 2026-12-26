// Minimal in-process bridge for the headless MuJoCo regression.
// Both builds use the SDK's actual observation, inference and action handling.
#include <unordered_map>
#include "s10_policy_runner.hpp"

static std::unique_ptr<S10PolicyRunner> runner;
extern "C" void start_episode(const char* weights) {
    if (!runner) runner = std::make_unique<S10PolicyRunner>("S10", weights);
    runner->OnEnter();
}

extern "C" void step_policy(const double* state, const double* cmd, double* out) {
    RobotBasicState robot;
    for (int i = 0; i < 3; ++i) {
        robot.base_omega[i] = state[i];
        for (int j = 0; j < 3; ++j) robot.base_rot_mat(i,j) = state[3+3*i+j];
    }
    for (int i = 0; i < 16; ++i) {
        robot.joint_pos[i] = state[12+i];
        robot.joint_vel[i] = state[28+i];
    }
    UserCommand user{};
    user.forward_vel_scale = cmd[0];
    user.side_vel_scale = cmd[1];
    user.turnning_vel_scale = cmd[2];
    auto action = runner->getRobotAction(robot, user);
    for (int i = 0; i < 16; ++i) {
        out[i] = action.kp[i];
        out[16+i] = action.kd[i];
        out[32+i] = action.goal_joint_pos[i];
        out[48+i] = action.goal_joint_vel[i];
    }
}
