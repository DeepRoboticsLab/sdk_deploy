#include "s10_policy_runner.hpp"
#include "basic_function.hpp"
#include <cstdlib>
#include <iomanip>

// Exercise the real ONNX model through the production runner, including its
// startup ramp and both sides of the 150-step gain transition.
int main(int argc, char** argv) {
    if (argc != 4) return 2;
    const float expected_kp = std::stof(argv[2]);
    const float expected_kd = std::stof(argv[3]);
    S10PolicyRunner runner("regression", argv[1]);
    runner.OnEnter();
    types::RobotBasicState state;
    types::UserCommand command{};
    std::cout << std::setprecision(9);
    for (int step = 0; step < 400; ++step) {
        const float t = step * 0.02f;
        state.base_rpy << 0.02f * std::sin(t), 0.03f * std::cos(t), 0.01f * t;
        state.base_rot_mat = RpyToRm(state.base_rpy);
        state.base_omega << 0.01f, -0.02f, 0.03f;
        for (int j = 0; j < 16; ++j) {
            state.joint_pos(j) = 0.1f * std::sin(t + j);
            state.joint_vel(j) = 0.1f * std::cos(t + j);
        }
        command.forward_vel_scale = 0.1f * std::sin(t);
        command.side_vel_scale = 0.05f * std::cos(t);
        command.turnning_vel_scale = 0.02f;
        auto action = runner.getRobotAction(state, command);
        auto values = action.ConvertToMat();
        if (!values.allFinite()) return 3;
        for (int j = 0; j < 16; ++j) {
            const float p = j % 4 == 3 ? 0.0f : expected_kp;
            const float d = j % 4 == 3 ? 0.8f : expected_kd;
            const float p_scale = step < 150 ? 0.2f + 0.8f * (step / 150.0f) : 1.0f;
            const float d_scale = step < 150 ? 1.5f : 1.0f;
            if (std::abs(action.kp(j) - p * p_scale) > 1e-4f ||
                std::abs(action.kd(j) - d * d_scale) > 1e-5f) return 4;
            std::cout << step << ',' << j;
            for (int k = 0; k < 5; ++k) std::cout << ',' << values(j, k);
            std::cout << '\n';
        }
    }
    return 0;
}
