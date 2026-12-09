#include "s10_policy_runner.hpp"
#include "s10_policy_gains.hpp"
#include "onnxruntime_c_api.h"

#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>

struct S10PolicyRunner::Impl {
    const OrtApi* ort = OrtGetApiBase()->GetApi(ORT_API_VERSION);
    OrtEnv* env = nullptr;
    OrtSession* session = nullptr;
    OrtMemoryInfo* memory_info = nullptr;
    const char* input_names[1] = {"obs"};
    const char* output_names[1] = {"actions"};
    const int64_t input_shape[2] = {1, 57};
    float action_scale[16]{};

    ~Impl() {
        if (memory_info) ort->ReleaseMemoryInfo(memory_info);
        if (session) ort->ReleaseSession(session);
        if (env) ort->ReleaseEnv(env);
    }
};

namespace {
const OrtApi* CheckOrt(OrtStatus* status, const OrtApi* api) {
    if (status != nullptr) {
        const char* message = api->GetErrorMessage(status);
        const std::string err = message ? message : "ONNX Runtime error";
        std::fflush(stdout);
        std::fprintf(stderr, "ONNX Runtime error: %s\n", err.c_str());
        std::fflush(stderr);
        api->ReleaseStatus(status);
        throw std::runtime_error(err);
    }
    return api;
}
}

S10PolicyRunner::S10PolicyRunner(const std::string &policy_name,
                                 const std::string &policy_path)
    : PolicyRunnerBase(policy_name), policy_path_(policy_path),
      impl_(std::make_unique<Impl>()) {
    const std::vector<std::string> robot_order = {
        "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint", "fl_wheel_joint",
        "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint", "fr_wheel_joint",
        "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint", "hl_wheel_joint",
        "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint", "hr_wheel_joint"};
    const std::vector<std::string> policy_order = {
        "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint",
        "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint",
        "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint",
        "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint",
        "fl_wheel_joint", "fr_wheel_joint", "hl_wheel_joint", "hr_wheel_joint"};
    const float action_scale[16] = {
        .125f, .25f, .25f, 5.f, .125f, .25f, .25f, 5.f,
        .125f, .25f, .25f, 5.f, .125f, .25f, .25f, 5.f};

    dof_default_policy.setZero(action_dim);
    dof_default_robot.setZero(action_dim);
    dof_default_policy << 0.05, -0.35, 0.65, -0.05, -0.35, 0.65, 0.05, 0.35, -0.65, -0.05, 0.35, -0.65, 0.0, 0.0, 0.0, 0.0;
    dof_default_robot << 0.05, -0.35, 0.65, 0.0, -0.05, -0.35, 0.65, 0.0, 0.05, 0.35, -0.65, 0.0, -0.05, 0.35, -0.65, 0.0;
    SetDecimation(4);
    robot2policy_idx = generate_permutation(robot_order, policy_order);
    policy2robot_idx = generate_permutation(policy_order, robot_order);

    kp_ = VecXf(16);
    kd_ = VecXf(16);
    for (int i = 0; i < motor_num; ++i) {
        kp_(i) = GetDefaultKp()[i];
        kd_(i) = GetDefaultKd()[i];
    }
    robot_action.kp = kp_;
    robot_action.kd = kd_;
    robot_action.tau_ff = VecXf::Zero(motor_num);
    robot_action.goal_joint_pos = VecXf::Zero(motor_num);
    robot_action.goal_joint_vel = VecXf::Zero(motor_num);
    last_action_eigen.setZero(action_dim);
    current_action_eigen.setZero(action_dim);
    tmp_action_eigen.setZero(action_dim);
    current_observation_.setZero(observation_dim);
    std::memcpy(impl_->action_scale, action_scale, sizeof(action_scale));

    CheckOrt(impl_->ort->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner", &impl_->env), impl_->ort);
    OrtSessionOptions* options = nullptr;
    CheckOrt(impl_->ort->CreateSessionOptions(&options), impl_->ort);
    const OrtStatus* option_status = impl_->ort->SetIntraOpNumThreads(options, 4);
    if (option_status) {
        CheckOrt(const_cast<OrtStatus*>(option_status), impl_->ort);
    }
    option_status = impl_->ort->SetSessionGraphOptimizationLevel(options, ORT_ENABLE_EXTENDED);
    if (option_status) {
        CheckOrt(const_cast<OrtStatus*>(option_status), impl_->ort);
    }
    if (access(policy_path_.c_str(), F_OK) != 0) {
        std::fflush(stdout);
        std::fprintf(stderr, "Model file not found: ");
        std::fwrite(policy_path_.data(), 1, policy_path_.size(), stderr);
        std::fprintf(stderr, "\n");
        std::fflush(stderr);
        throw std::runtime_error("Model file missing");
    }
    CheckOrt(impl_->ort->CreateSession(impl_->env, policy_path_.c_str(), options, &impl_->session), impl_->ort);
    impl_->ort->ReleaseSessionOptions(options);
    CheckOrt(impl_->ort->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &impl_->memory_info), impl_->ort);
}

S10PolicyRunner::~S10PolicyRunner() = default;

std::vector<int> S10PolicyRunner::generate_permutation(
    const std::vector<std::string>& from,
    const std::vector<std::string>& to, int default_index) {
    std::vector<int> permutation;
    for (const auto& name : to) {
        int index = default_index;
        for (int i = static_cast<int>(from.size()) - 1; i >= 0; --i) {
            if (name == from[i]) {
                index = i;
                break;
            }
        }
        permutation.push_back(index);
    }
    return permutation;
}

void S10PolicyRunner::DisplayPolicyInfo() {
    std::printf("S10 policy: ");
    std::fwrite(policy_path_.data(), 1, policy_path_.size(), stdout);
    std::printf(", observation=%d, action=%d, decimation=%d\n",
                observation_dim, action_dim, decimation_);
    std::fflush(stdout);
}

void S10PolicyRunner::OnEnter() {
    run_cnt_ = 0;
    time_step = 0.;
    cmd_vel_input_.setZero();
    last_action_eigen.setZero(action_dim);
    current_action_eigen.setZero(action_dim);
    tmp_action_eigen.setZero(action_dim);
    current_observation_.setZero(observation_dim);
    motor_p_eigen.setZero(action_dim);
    motor_v_eigen.setZero(action_dim);
    robot_action.goal_joint_vel = VecXf::Zero(action_dim);
    robot_action.kp = kp_;
    robot_action.kd = kd_;
    robot_action.tau_ff = VecXf::Zero(action_dim);
}

VecXf S10PolicyRunner::Onnx_infer(VecXf current_observation) {
    struct ValueGuard {
        const OrtApi* api;
        OrtValue* value = nullptr;

        ~ValueGuard() { if (value) api->ReleaseValue(value); }
    };
    ValueGuard input{impl_->ort};
    ValueGuard output{impl_->ort};
    CheckOrt(impl_->ort->CreateTensorWithDataAsOrtValue(
        impl_->memory_info, current_observation.data(),
        current_observation.size() * sizeof(float), impl_->input_shape,
        sizeof(impl_->input_shape) / sizeof(impl_->input_shape[0]), ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT, &input.value), impl_->ort);
    CheckOrt(impl_->ort->Run(impl_->session, nullptr, impl_->input_names, &input.value, 1,
        impl_->output_names, 1, &output.value), impl_->ort);
    float* action_data = nullptr;
    CheckOrt(impl_->ort->GetTensorMutableData(output.value, reinterpret_cast<void**>(&action_data)), impl_->ort);
    VecXf action(action_dim);
    std::memcpy(action.data(), action_data, action_dim * sizeof(float));
    return action;
}

RobotAction S10PolicyRunner::getRobotAction(const RobotBasicState &ro, const UserCommand &uc) {
    const Vec3f command_vec(uc.forward_vel_scale * 1.5, uc.side_vel_scale * 0.5, uc.turnning_vel_scale * 0.6);
    const Vec3f projected_gravity_vec = ro.base_rot_mat.inverse() * gravity_direction;
    for (int i = 0; i < action_dim; ++i) {
        joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
        joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
    }
    joint_pos_rl.segment(12, 4).setZero();
    joint_pos_rl -= dof_default_policy;

    int offset = 0;
    const Vec3f angular_velocity = ro.base_omega * omega_scale_;
    for (int i = 0; i < 3; ++i) current_observation_(offset++) = angular_velocity(i);
    for (int i = 0; i < 3; ++i) current_observation_(offset++) = projected_gravity_vec(i);
    for (int i = 0; i < 3; ++i) current_observation_(offset++) = command_vec(i);
    for (int i = 0; i < action_dim; ++i) current_observation_(offset++) = joint_pos_rl(i);
    for (int i = 0; i < action_dim; ++i) current_observation_(offset++) = joint_vel_rl(i);
    for (int i = 0; i < action_dim; ++i) current_observation_(offset++) = last_action_eigen(i);

    current_action_eigen = Onnx_infer(current_observation_);
    last_action_eigen = current_action_eigen;
    if (run_cnt_ < 150) {
        float ratio = run_cnt_ / 150.0;
        current_action_eigen *= ratio;
        robot_action.kp = kp_ * static_cast<float>(0.2 + 0.8 * ratio);
        robot_action.kd = kd_ * 1.5f;
    } else {
        robot_action.kp = kp_;
        robot_action.kd = kd_;
    }
    for (int i = 0; i < action_dim; ++i) {
        tmp_action_eigen(i) = current_action_eigen(policy2robot_idx[i]);
        tmp_action_eigen(i) *= impl_->action_scale[i];
    }
    tmp_action_eigen += dof_default_robot;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 3; ++j) {
            robot_action.goal_joint_pos(i * 4 + j) = tmp_action_eigen(i * 4 + j);
            robot_action.goal_joint_vel(i * 4 + j) = 0.f;
        }
        robot_action.goal_joint_vel(i * 4 + 3) = tmp_action_eigen(i * 4 + 3);
    }
    ++run_cnt_;
    ++time_step;
    return robot_action;
}

void S10PolicyRunner::setDefaultJointPos(const VecXf& pos) {
    dof_pos_default_.setZero(motor_num);
    for (int i = 0; i < motor_num; ++i) dof_pos_default_(i) = pos(i);
}

double S10PolicyRunner::getCurrentTime() {
    clock_gettime(CLOCK_MONOTONIC, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9;
}
