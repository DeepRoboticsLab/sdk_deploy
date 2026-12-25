// Standalone differential test. Compile the same driver against both source trees.
#include <array>
#include <fstream>
#include <unordered_map>
#include <Eigen/Geometry>
#include "s10_policy_runner.hpp"

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    S10PolicyRunner policy("s10_policy", argv[1]);
    RobotBasicState robot;
    UserCommand command{};
    std::ofstream out(argv[2], std::ios::binary);
    for (int episode = 0; episode < 2; ++episode) {
        policy.OnEnter();
        for (int i = 0; i < 200; ++i) {
            const float t = (episode * 200 + i) * 0.02f;
            command.forward_vel_scale = 0.4f * std::sin(t);
            command.side_vel_scale = 0.2f * std::cos(t);
            command.turnning_vel_scale = -0.1f * std::sin(3 * t);
            robot.base_omega << 0.02f * t, -0.1f, 0.12f;
            robot.base_rot_mat = (Eigen::AngleAxisf(0.02f * t, Vec3f::UnitY()) *
                                  Eigen::AngleAxisf(0.03f, Vec3f::UnitX())).matrix();
            for (int j = 0; j < 16; ++j) {
                robot.joint_pos(j) = 0.4f * std::sin(t + j);
                robot.joint_vel(j) = 0.4f * std::cos(t + j);
            }
            auto action = policy.getRobotAction(robot, command).ConvertToMat();
            if (!action.allFinite() || action.rows() != 16 || action.cols() != 5) return 1;
            out.write(reinterpret_cast<const char*>(action.data()), action.size() * sizeof(float));
        }
    }
    out.close();
    return out ? 0 : 1;
}
