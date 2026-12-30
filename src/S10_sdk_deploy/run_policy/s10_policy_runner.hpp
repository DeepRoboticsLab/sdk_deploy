#pragma once

#include "policy_runner_base.hpp"
#include <array>
#include <ctime>
#include <memory>
#include <string>
#include <vector>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    struct OrtImpl;
    std::unique_ptr<OrtImpl> ort_;

    VecXf kp_, kd_;
    VecXf dof_default_eigen_policy, dof_default_eigen_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0.f, 0.f, -1.f);
    VecXf dof_pos_default_;
    timespec system_time{};

    static constexpr int motor_num = 16;
    static constexpr int observation_dim = 57;
    static constexpr int action_dim = 16;
    float agent_timestep = 0.02f;
    float current_time = 0.f;
    bool is_fallen = true;

    VecXf joint_pos_rl = VecXf(action_dim);
    VecXf joint_vel_rl = VecXf(action_dim);

    const std::string policy_path_;

    float omega_scale_ = 0.25f;
    float dof_vel_scale_ = 0.05f;
    VecXf imu_w_eigen, base_acc_eigen, motor_p_eigen, motor_v_eigen,
          current_action_eigen, last_action_eigen, current_observation_, projected_gravity,
          tmp_action_eigen;

    RobotAction robot_action;
    std::vector<std::string> robot_order;
    std::vector<std::string> policy_order;
    std::vector<float> action_scale_robot;

    std::vector<int> robot2policy_idx, policy2robot_idx;
    VecXf command;
    float time_step = 0.f;
    int stop_count = 1000;

public:
    S10PolicyRunner(const std::string& policy_name, const std::string& policy_path);
    ~S10PolicyRunner() override;

    std::vector<int> generate_permutation(
        const std::vector<std::string>& from,
        const std::vector<std::string>& to,
        int default_index = 0);

    void DisplayPolicyInfo() override;
    void OnEnter() override;
    VecXf Onnx_infer(VecXf current_observation);
    RobotAction getRobotAction(const RobotBasicState& ro, const UserCommand& uc) override;
    void setDefaultJointPos(const VecXf& pos);
    double getCurrentTime();
};
