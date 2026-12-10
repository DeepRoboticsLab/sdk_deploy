/**
 * @file s10_policy_runner.cpp
 * @brief S10PolicyRunner implementation isolated from ROS 2 / state machine headers.
 *
 * Keeps ONNX Runtime headers and Eigen/LU confined to this translation unit,
 * and reads kp/kd from the pure-POD leaf unit s10_policy_gains.cpp.
 */

#include "s10_policy_runner.hpp"
#include "s10_policy_gains.h"

#include <Eigen/LU>
#include <onnxruntime_c_api.h>
#include <onnxruntime_cxx_api.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <ctime>
#include <iostream>
#include <stdexcept>
#include <unordered_map>
#include <utility>

struct S10PolicyRunner::Impl {
    VecXf kp_, kd_;
    VecXf dof_default_eigen_policy, dof_default_eigen_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0.f, 0.f, -1.f);
    VecXf dof_pos_default_;
    timespec system_time{};

    const int motor_num = 16;
    const int observation_dim = 57;
    const int action_dim = 16;
    float agent_timestep = 0.02f;
    float current_time = 0.f;
    bool is_fallen = true;

    VecXf joint_pos_rl = VecXf(action_dim);  // in rl sequence
    VecXf joint_vel_rl = VecXf(action_dim);

    const std::string policy_path_;

    float omega_scale_ = 0.25f;
    float dof_vel_scale_ = 0.05f;
    float warmup_steps_ = 150.0f;
    float warmup_kp_min_ratio_ = 0.2f;
    float warmup_kd_scale_ = 1.5f;

    VecXf imu_w_eigen, base_acc_eigen, motor_p_eigen, motor_v_eigen,
          current_action_eigen, last_action_eigen, current_observation_, projected_gravity,
          tmp_action_eigen;

    RobotAction robot_action;
    std::vector<std::string> robot_order = {
        "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint", "fl_wheel_joint",
        "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint", "fr_wheel_joint",
        "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint", "hl_wheel_joint",
        "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint", "hr_wheel_joint"};

    std::vector<std::string> policy_order = {
        "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint",
        "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint",
        "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint",
        "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint",
        "fl_wheel_joint", "fr_wheel_joint", "hl_wheel_joint", "hr_wheel_joint",
    };

    std::vector<float> action_scale_robot = {0.125f, 0.25f, 0.25f, 5.f,
                                             0.125f, 0.25f, 0.25f, 5.f,
                                             0.125f, 0.25f, 0.25f, 5.f,
                                             0.125f, 0.25f, 0.25f, 5.f};

    Ort::SessionOptions session_options_{};
    Ort::Session session_{nullptr};
    Ort::Env env_;
    std::vector<int> robot2policy_idx, policy2robot_idx;

    const char* input_names_[1] = {"obs"};
    const char* output_names_[1] = {"actions"};
    VecXf command;
    Ort::MemoryInfo memory_info{nullptr};
    const std::array<int64_t, 2> input_observationShape = {1, observation_dim};

    float time_step = 0.f;
    int stop_count = 1000;

    explicit Impl(const std::string& policy_path)
        : policy_path_(policy_path),
          env_(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner"),
          session_options_{},
          session_{nullptr},
          memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {}
};

S10PolicyRunner::S10PolicyRunner(const std::string& policy_name, const std::string& policy_path)
    : PolicyRunnerBase(policy_name),
      impl_(std::make_unique<Impl>(policy_path)) {
    impl_->dof_default_eigen_policy.setZero(impl_->action_dim);
    impl_->dof_default_eigen_robot.setZero(impl_->action_dim);
    impl_->dof_default_eigen_policy << 0.05f, -0.35f,  0.65f,
                                      -0.05f, -0.35f,  0.65f,
                                       0.05f,  0.35f, -0.65f,
                                      -0.05f,  0.35f, -0.65f,
                                       0.0f, 0.0f, 0.0f, 0.0f;
    impl_->dof_default_eigen_robot << 0.05f, -0.35f,  0.65f, 0.0f,
                                     -0.05f, -0.35f,  0.65f, 0.0f,
                                      0.05f,  0.35f, -0.65f, 0.0f,
                                     -0.05f,  0.35f, -0.65f, 0.0f;
    SetDecimation(4);
    impl_->session_options_.SetIntraOpNumThreads(4);
    impl_->session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);

    if (access(impl_->policy_path_.c_str(), F_OK) != 0) {
        std::cerr << "Model file not found: " << impl_->policy_path_ << std::endl;
        throw std::runtime_error("Model file missing");
    }

    impl_->session_ = Ort::Session(impl_->env_, impl_->policy_path_.c_str(), impl_->session_options_);

    const auto& gains = s10_policy::GetS10PolicyGains();
    impl_->kp_ = Vec4f(gains.leg_kp[0], gains.leg_kp[1], gains.leg_kp[2], gains.leg_kp[3]).replicate(4, 1);
    impl_->kd_ = Vec4f(gains.leg_kd[0], gains.leg_kd[1], gains.leg_kd[2], gains.leg_kd[3]).replicate(4, 1);
    impl_->warmup_steps_ = gains.warmup_steps;
    impl_->warmup_kp_min_ratio_ = gains.warmup_kp_min_ratio;
    impl_->warmup_kd_scale_ = gains.warmup_kd_scale;

    impl_->robot2policy_idx = generate_permutation(impl_->robot_order, impl_->policy_order);
    impl_->policy2robot_idx = generate_permutation(impl_->policy_order, impl_->robot_order);

    impl_->robot_action.kp = impl_->kp_;
    impl_->robot_action.kd = impl_->kd_;
    impl_->robot_action.tau_ff = VecXf::Zero(impl_->motor_num);
    impl_->robot_action.goal_joint_pos = VecXf::Zero(impl_->motor_num);
    impl_->robot_action.goal_joint_vel = VecXf::Zero(impl_->motor_num);

    impl_->current_observation_.setZero(impl_->observation_dim);
    impl_->last_action_eigen.setZero(impl_->action_dim);
    impl_->tmp_action_eigen.setZero(impl_->action_dim);
    impl_->current_action_eigen.setZero(impl_->action_dim);

    impl_->memory_info = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator, OrtMemType::OrtMemTypeDefault);
}

S10PolicyRunner::~S10PolicyRunner() = default;
S10PolicyRunner::S10PolicyRunner(S10PolicyRunner&&) noexcept = default;
S10PolicyRunner& S10PolicyRunner::operator=(S10PolicyRunner&&) noexcept = default;

std::vector<int> S10PolicyRunner::generate_permutation(
    const std::vector<std::string>& from,
    const std::vector<std::string>& to,
    int default_index) {
    std::unordered_map<std::string, int> idx_map;
    for (size_t i = 0; i < from.size(); ++i) {
        idx_map[from[i]] = static_cast<int>(i);
    }

    std::vector<int> perm;
    perm.reserve(to.size());
    for (const auto& name : to) {
        auto it = idx_map.find(name);
        if (it != idx_map.end()) {
            perm.push_back(it->second);
        } else {
            perm.push_back(default_index);
        }
    }
    return perm;
}

void S10PolicyRunner::DisplayPolicyInfo() {}

void S10PolicyRunner::OnEnter() {
    run_cnt_ = 0;
    cmd_vel_input_.setZero();
    impl_->last_action_eigen.setZero(impl_->action_dim);
    impl_->tmp_action_eigen.setZero(impl_->action_dim);
    impl_->motor_p_eigen.setZero(12);
    impl_->motor_v_eigen.setZero(impl_->motor_num);
}

VecXf S10PolicyRunner::Onnx_infer(VecXf current_observation) {
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        impl_->memory_info,
        current_observation.data(),
        current_observation.size(),
        impl_->input_observationShape.data(),
        impl_->input_observationShape.size());

    std::vector<Ort::Value> inputs;
    inputs.emplace_back(std::move(input_tensor));

    auto outputs = impl_->session_.Run(
        Ort::RunOptions{nullptr},
        impl_->input_names_,
        inputs.data(),
        1,
        impl_->output_names_,
        1);

    float* action_data = outputs[0].GetTensorMutableData<float>();
    Eigen::Map<Eigen::VectorXf> action_map(action_data, impl_->action_dim);
    return VecXf(action_map);
}

RobotAction S10PolicyRunner::getRobotAction(const RobotBasicState& ro, const UserCommand& uc) {
    Vec3f base_omgea = ro.base_omega * impl_->omega_scale_;
    Vec3f projected_gravity = ro.base_rot_mat.inverse() * impl_->gravity_direction;
    Vec3f command = Vec3f(uc.forward_vel_scale * 1.5f, uc.side_vel_scale * 0.5f, uc.turnning_vel_scale * 0.6f);

    for (int i = 0; i < impl_->action_dim; ++i) {
        impl_->joint_pos_rl(i) = ro.joint_pos(impl_->robot2policy_idx[i]);
        impl_->joint_vel_rl(i) = ro.joint_vel(impl_->robot2policy_idx[i]) * impl_->dof_vel_scale_;
    }
    impl_->joint_pos_rl.segment(12, 4).setZero();

    impl_->joint_pos_rl -= impl_->dof_default_eigen_policy;
    impl_->current_observation_ << base_omgea,
                                   projected_gravity,
                                   command,
                                   impl_->joint_pos_rl,
                                   impl_->joint_vel_rl,
                                   impl_->last_action_eigen;

    impl_->current_action_eigen = Onnx_infer(impl_->current_observation_);
    impl_->last_action_eigen = impl_->current_action_eigen;

    if (run_cnt_ < static_cast<int>(impl_->warmup_steps_)) {
        float ratio = static_cast<float>(run_cnt_) / impl_->warmup_steps_;
        impl_->current_action_eigen *= ratio;
        impl_->robot_action.kp = impl_->kp_ * (impl_->warmup_kp_min_ratio_ + (1.0f - impl_->warmup_kp_min_ratio_) * ratio);
        impl_->robot_action.kd = impl_->kd_ * impl_->warmup_kd_scale_;
    } else {
        impl_->robot_action.kp = impl_->kp_;
        impl_->robot_action.kd = impl_->kd_;
    }

    for (int i = 0; i < impl_->action_dim; ++i) {
        impl_->tmp_action_eigen(i) = impl_->current_action_eigen(impl_->policy2robot_idx[i]);
        impl_->tmp_action_eigen(i) *= impl_->action_scale_robot[i];
    }
    impl_->tmp_action_eigen += impl_->dof_default_eigen_robot;

    for (int i = 0; i < 4; ++i) {
        impl_->robot_action.goal_joint_pos.segment(i * 4, 3) = impl_->tmp_action_eigen.segment(i * 4, 3);
        impl_->robot_action.goal_joint_vel(i * 4 + 3) = impl_->tmp_action_eigen(i * 4 + 3);
    }

    ++run_cnt_;
    ++impl_->time_step;
    return impl_->robot_action;
}

void S10PolicyRunner::setDefaultJointPos(const VecXf& pos) {
    impl_->dof_pos_default_.setZero(impl_->motor_num);
    for (int i = 0; i < impl_->motor_num; ++i) {
        impl_->dof_pos_default_(i) = pos(i);
    }
}

double S10PolicyRunner::getCurrentTime() {
    clock_gettime(1, &impl_->system_time);
    return impl_->system_time.tv_sec + impl_->system_time.tv_nsec / 1e9;
}
