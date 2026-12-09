#pragma once

#include "policy_runner_base.hpp"
#include <ctime>
#include <memory>
#include <vector>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    struct Impl;

    VecXf kp_, kd_;
    VecXf dof_default_policy, dof_default_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
    VecXf dof_pos_default_;
    timespec system_time{};

    const int motor_num = 16;
    const int observation_dim = 57;
    const int action_dim = 16;
    float agent_timestep = 0.02;
    float current_time = 0;
    bool is_fallen = true;

    VecXf joint_pos_rl = VecXf(action_dim);
    VecXf joint_vel_rl = VecXf(action_dim);

    const std::string policy_path_;
    std::unique_ptr<Impl> impl_;

    float omega_scale_ = 0.25;
    float dof_vel_scale_ = 0.05;
    VecXf imu_w_eigen, base_acc_eigen, motor_p_eigen, motor_v_eigen,
          current_action_eigen, last_action_eigen, current_observation_,
          projected_gravity, tmp_action_eigen;

    RobotAction robot_action;
    std::vector<int> robot2policy_idx, policy2robot_idx;
    VecXf command;

    float time_step = 0.;
    int stop_count = 1000;

public:
    S10PolicyRunner(const std::string &policy_name, const std::string &policy_path);
    ~S10PolicyRunner() override;

    std::vector<int> generate_permutation(
        const std::vector<std::string>& from,
        const std::vector<std::string>& to,
        int default_index = 0);

    void DisplayPolicyInfo() override;
    void OnEnter() override;
    VecXf Onnx_infer(VecXf current_observation);
    RobotAction getRobotAction(const RobotBasicState &ro, const UserCommand &uc) override;
    void setDefaultJointPos(const VecXf& pos);
    double getCurrentTime();
};
