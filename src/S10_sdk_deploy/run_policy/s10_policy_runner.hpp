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
#include <unistd.h>

#include <iostream>

#define PI 3.14159265358979323846

#include "policy_runner_base.hpp"
#include "policy_gains.h"
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <unordered_map>
#include <ctime>
#include <cmath>
#include <utility>
#include <onnxruntime_cxx_api.h>
#include <onnxruntime_c_api.h>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    std::array<float, 16> kp_{}, kd_{};
    const std::array<float, 16> dof_default_eigen_policy = {
        0.05f, -0.35f, 0.65f, -0.05f, -0.35f, 0.65f,
        0.05f, 0.35f, -0.65f, -0.05f, 0.35f, -0.65f, 0.f, 0.f, 0.f, 0.f};
    const std::array<float, 16> dof_default_eigen_robot = {
        0.05f, -0.35f, 0.65f, 0.f, -0.05f, -0.35f, 0.65f, 0.f,
        0.05f, 0.35f, -0.65f, 0.f, -0.05f, 0.35f, -0.65f, 0.f};
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
    VecXf dof_pos_default_;
    timespec system_time;

    const int motor_num = 16;
    const int observation_dim = 57;
    const int action_dim = 16;
    float agent_timestep = 0.02;
    float current_time;
    bool is_fallen = true;

    const std::string policy_path_;

    float omega_scale_ = 0.25;
    float dof_vel_scale_ = 0.05;

    std::array<float, 16> current_action_eigen{}, last_action_eigen{}, tmp_action_eigen{};
    std::array<float, 57> current_observation_{};

    RobotAction robot_action;
    const std::array<float, 16> action_scale_robot = {0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5};


    Ort::SessionOptions session_options_;
    Ort::Session session_{nullptr};
    
    Ort::Env env_;
    // Fixed S10 joint orders; retain generate_permutation for external callers.
    const std::array<int, 16> robot2policy_idx =
        {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, 3, 7, 11, 15};
    const std::array<int, 16> policy2robot_idx =
        {0, 1, 2, 12, 3, 4, 5, 13, 6, 7, 8, 14, 9, 10, 11, 15};

    const char* input_names_[1] = {"obs"}; // must keep the same as model export
    const char* output_names_[1] = {"actions"};
    Ort::MemoryInfo memory_info{nullptr};
    const std::array<int64_t, 2> input_observationShape = {1, observation_dim};
    
    float time_step = 0.;
    int stop_count = 1000;

public:
    S10PolicyRunner(const std::string &policy_name, const std::string &policy_path) :
            PolicyRunnerBase(policy_name), policy_path_(policy_path),env_(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner"),
            session_options_{},
            session_{nullptr},
            memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {

        SetDecimation(4);
        session_options_.SetIntraOpNumThreads(4);
        session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
        
        if (access(policy_path_.c_str(), F_OK) != 0) {
            std::cerr << "Model file not found: " << policy_path_ << std::endl;
            throw std::runtime_error("Model file missing");
            }

        // 加载模型
        session_ = Ort::Session(env_, policy_path_.c_str(), session_options_);
        const auto gains = GetS10PolicyGains();
        for (int i = 0; i < motor_num; ++i) {
            kp_[i] = gains.kp[i % 4];
            kd_[i] = gains.kd[i % 4];
        }

        robot_action.kp.resize(motor_num);
        robot_action.kd.resize(motor_num);
        std::copy_n(kp_.data(), motor_num, robot_action.kp.data());
        std::copy_n(kd_.data(), motor_num, robot_action.kd.data());
        robot_action.tau_ff = VecXf::Zero(motor_num);
        robot_action.goal_joint_pos = VecXf::Zero(motor_num);
        robot_action.goal_joint_vel = VecXf::Zero(motor_num);


        current_observation_.fill(0.f);
        last_action_eigen.fill(0.f);
        tmp_action_eigen.fill(0.f);
        current_action_eigen.fill(0.f);

        memory_info = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator, OrtMemType::OrtMemTypeDefault);
    }

    ~S10PolicyRunner() override = default;

    std::vector<int> generate_permutation(
        const std::vector<std::string>& from, 
        const std::vector<std::string>& to, 
        int default_index = 0) 
    {
        std::unordered_map<std::string, int> idx_map;
        for (int i = 0; i < from.size(); ++i) {
            idx_map[from[i]] = i;
        }

        std::vector<int> perm;
        for (const auto& name : to) {
            auto it = idx_map.find(name);
            if (it != idx_map.end()) {
                perm.push_back(it->second);
            } else {
                perm.push_back(default_index);  // 如果找不到，就填默认值
            }
        }

        return perm;
    }

    void DisplayPolicyInfo(){}

    void OnEnter() {
        run_cnt_ = 0;
        cmd_vel_input_.setZero();
        last_action_eigen.fill(0.f);
        tmp_action_eigen.fill(0.f);
    }

private:
    void RunOnnx(float *observation, std::size_t count, float *actions) {
        Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info, observation, count,
            input_observationShape.data(), input_observationShape.size());
        Ort::Value output_tensor{nullptr};
        session_.Run(Ort::RunOptions{nullptr}, input_names_, &input_tensor, 1,
                     output_names_, &output_tensor, 1);
        std::copy_n(output_tensor.GetTensorMutableData<float>(), action_dim, actions);
    }
public:
    VecXf Onnx_infer(VecXf current_observation) {
        VecXf actions(action_dim);
        RunOnnx(current_observation.data(), current_observation.size(), actions.data());
        return actions;
    }

    RobotAction getRobotAction(const RobotBasicState &ro, const UserCommand &uc) {

        Vec3f base_omgea = ro.base_omega * omega_scale_;
        Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
        Vec3f command = Vec3f(uc.forward_vel_scale * 1.5, uc.side_vel_scale * 0.5, uc.turnning_vel_scale * 0.6);

        // The model consumes 3 + 3 + 3 + 16 + 16 + 16 contiguous floats.
        float *observation = current_observation_.data();
        auto positions = std::copy_n(base_omgea.data(), 3, observation);
        positions = std::copy_n(projected_gravity.data(), 3, positions);
        positions = std::copy_n(command.data(), 3, positions);
        auto velocities = positions + action_dim;
        for (int i = 0; i < action_dim; ++i) {
            const int joint = robot2policy_idx[i];
            const float position = i < 12 ? ro.joint_pos(joint) : 0.f;
            positions[i] = position - dof_default_eigen_policy[i];
            velocities[i] = ro.joint_vel(joint) * dof_vel_scale_;
        }
        std::copy_n(last_action_eigen.data(), action_dim, velocities + action_dim);

        // Retain the old by-value observation input and copy model output before
        // releasing its Ort::Value; fixed dimensions need no dynamic vectors.
        auto input_observation = current_observation_;
        RunOnnx(input_observation.data(), input_observation.size(), current_action_eigen.data());
        last_action_eigen = current_action_eigen;

        if (run_cnt_ < 150){
            float ratio = run_cnt_/ 150.0;
            const float kp_scale = 0.2 + 0.8 * ratio;
            for (int i = 0; i < action_dim; ++i) {
                current_action_eigen[i] *= ratio;
                robot_action.kp(i) = kp_[i] * kp_scale;
                robot_action.kd(i) = kd_[i] * 1.5f;
            }
        }
        else{
            std::copy_n(kp_.data(), action_dim, robot_action.kp.data());
            std::copy_n(kd_.data(), action_dim, robot_action.kd.data());
        }

        
        for (int joint = 0; joint < action_dim; ++joint) {
            tmp_action_eigen[joint] = current_action_eigen[policy2robot_idx[joint]] * action_scale_robot[joint];
        }
        for (int joint = 0; joint < action_dim; ++joint) {
            tmp_action_eigen[joint] += dof_default_eigen_robot[joint];
        }
        for (int joint = 0; joint < action_dim; ++joint) {
            const float target = tmp_action_eigen[joint];
            if (joint % 4 == 3) {
                robot_action.goal_joint_vel(joint) = target;
            } else {
                robot_action.goal_joint_pos(joint) = target;
            }
        }

        ++run_cnt_;
        ++time_step;
        return robot_action;
    }

    void setDefaultJointPos(const VecXf& pos){
        dof_pos_default_.setZero(motor_num); 
        for(int i=0;i<motor_num;++i) {
            dof_pos_default_(i) = pos(i);
        }
    }

    double getCurrentTime() {
        clock_gettime(1, &system_time);
        return system_time.tv_sec + system_time.tv_nsec / 1e9;
    }
};
