#pragma once
#ifndef PI
#define PI 3.14159265358979323846
#endif

#include "policy_runner_base.hpp"
#include <array>
#include <cmath>
#include <ctime>
#include <memory>
#include <string>
#include <utility>
#include <vector>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    const int motor_num = 16;
    const int observation_dim = 57;
    const int action_dim = 16;

    struct OrtImpl;
    std::unique_ptr<OrtImpl> ort_impl_;

    VecXf kp_, kd_;
    VecXf dof_default_eigen_policy, dof_default_eigen_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
    VecXf dof_pos_default_;
    timespec system_time;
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

    void DisplayPolicyInfo();
    void OnEnter() override;
    VecXf Onnx_infer(VecXf current_observation);
    RobotAction getRobotAction(const RobotBasicState &ro, const UserCommand &uc) override;
    void setDefaultJointPos(const VecXf& pos);
    double getCurrentTime();
};
