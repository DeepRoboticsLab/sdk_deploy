/**
 * @file s10_policy_runner.hpp
 * @brief s10_policy_runner
 * @author Bo (Percy) Peng
 * @version 1.0
 * @date 2025-11-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */

#pragma once
#define PI 3.14159265358979323846

#include "policy_runner_base.hpp"
#include <array>
#include <ctime>
#include <memory>
#include <string>
#include <vector>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    struct OrtContext;

    // Default kp_/kd_ gains are defined in run_policy/s10_policy_gains.cpp
    // (GetS10PolicyGains()) as the single source of truth for sub-second
    // incremental parameter tuning without recompiling heavy headers.
    VecXf kp_, kd_;
    VecXf dof_default_eigen_policy, dof_default_eigen_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
    VecXf dof_pos_default_;
    timespec system_time;

    const int motor_num = 16;
    const int observation_dim = 57;
    const int action_dim = 16;
    float agent_timestep = 0.02;
    float current_time;
    bool is_fallen = true;

    VecXf joint_pos_rl = VecXf(action_dim);
    VecXf joint_vel_rl = VecXf(action_dim);

    const std::string policy_path_;

    float omega_scale_ = 0.25;
    float dof_vel_scale_ = 0.05;
    VecXf imu_w_eigen, base_acc_eigen, motor_p_eigen, motor_v_eigen,
          current_action_eigen, last_action_eigen, current_observation_, projected_gravity,
          tmp_action_eigen;

    RobotAction robot_action;
    std::vector<std::string> robot_order;
    std::vector<std::string> policy_order;
    std::vector<float> action_scale_robot;

    std::unique_ptr<OrtContext> ort_;
    std::vector<int> robot2policy_idx, policy2robot_idx;

    const char* input_names_[1] = {"obs"};
    const char* output_names_[1] = {"actions"};
    VecXf command;
    const std::array<int64_t, 2> input_observationShape = {1, observation_dim};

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
