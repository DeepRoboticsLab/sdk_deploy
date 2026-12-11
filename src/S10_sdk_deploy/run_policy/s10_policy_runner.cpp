#include "s10_policy_runner.hpp"
#include "s10_policy_gains.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <unistd.h>

#include <onnxruntime_c_api.h>

struct S10PolicyRunner::OrtImpl {
    const OrtApi* api = nullptr;
    OrtEnv* env = nullptr;
    OrtSessionOptions* session_options = nullptr;
    OrtSession* session = nullptr;
    OrtMemoryInfo* memory_info = nullptr;

    void CheckStatus(OrtStatus* status, const char* context) const {
        if (status != nullptr) {
            std::string msg = std::string(context) + ": " + api->GetErrorMessage(status);
            api->ReleaseStatus(status);
            throw std::runtime_error(msg);
        }
    }

    OrtImpl() {
        api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
        if (!api) {
            throw std::runtime_error("Failed to acquire ONNX Runtime C API");
        }
        CheckStatus(api->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner", &env), "CreateEnv");
        CheckStatus(api->CreateSessionOptions(&session_options), "CreateSessionOptions");
        CheckStatus(api->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &memory_info),
                    "CreateCpuMemoryInfo");
    }

    ~OrtImpl() {
        if (api) {
            if (session) api->ReleaseSession(session);
            if (memory_info) api->ReleaseMemoryInfo(memory_info);
            if (session_options) api->ReleaseSessionOptions(session_options);
            if (env) api->ReleaseEnv(env);
        }
    }
};

S10PolicyRunner::S10PolicyRunner(const std::string &policy_name, const std::string &policy_path)
    : PolicyRunnerBase(policy_name),
      ort_impl_(std::make_unique<OrtImpl>()),
      policy_path_(policy_path) {

    dof_default_eigen_policy.setZero(action_dim);
    dof_default_eigen_robot.setZero(action_dim);
    dof_default_eigen_policy << 0.05, -0.35,  0.65,
                                -0.05, -0.35,  0.65,
                                0.05,  0.35, -0.65,
                                -0.05,  0.35, -0.65,
                                0.0, 0.0, 0.0, 0.0;
    dof_default_eigen_robot << 0.05, -0.35,  0.65, 0.0,
                               -0.05, -0.35,  0.65, 0.0,
                               0.05,  0.35, -0.65, 0.0,
                               -0.05,  0.35, -0.65, 0.0;
    SetDecimation(4);
    ort_impl_->CheckStatus(
        ort_impl_->api->SetIntraOpNumThreads(ort_impl_->session_options, 4),
        "SetIntraOpNumThreads");
    ort_impl_->CheckStatus(
        ort_impl_->api->SetSessionGraphOptimizationLevel(
            ort_impl_->session_options, ORT_ENABLE_EXTENDED),
        "SetSessionGraphOptimizationLevel");

    if (access(policy_path_.c_str(), F_OK) != 0) {
        std::fprintf(stderr, "Model file not found: %s\n", policy_path_.c_str());
        throw std::runtime_error("Model file missing");
    }

    // 加载模型
    ort_impl_->CheckStatus(
        ort_impl_->api->CreateSession(
            ort_impl_->env, policy_path_.c_str(), ort_impl_->session_options, &ort_impl_->session),
        "CreateSession");

    const S10PolicyGains& gains = GetS10PolicyGains();
    kp_ = Vec4f(gains.kp[0], gains.kp[1], gains.kp[2], gains.kp[3]).replicate(4, 1);
    kd_ = Vec4f(gains.kd[0], gains.kd[1], gains.kd[2], gains.kd[3]).replicate(4, 1);

    robot2policy_idx = generate_permutation(robot_order, policy_order);
    policy2robot_idx = generate_permutation(policy_order, robot_order);

    robot_action.kp = kp_;
    robot_action.kd = kd_;
    robot_action.tau_ff = VecXf::Zero(motor_num);
    robot_action.goal_joint_pos = VecXf::Zero(motor_num);
    robot_action.goal_joint_vel = VecXf::Zero(motor_num);

    current_observation_.setZero(observation_dim);
    last_action_eigen.setZero(action_dim);
    tmp_action_eigen.setZero(action_dim);
    current_action_eigen.setZero(action_dim);
}

S10PolicyRunner::~S10PolicyRunner() = default;

std::vector<int> S10PolicyRunner::generate_permutation(
    const std::vector<std::string>& from,
    const std::vector<std::string>& to,
    int default_index) {
    std::vector<int> perm;
    perm.reserve(to.size());
    for (const auto& name : to) {
        int found = default_index;
        for (int i = 0; i < static_cast<int>(from.size()); ++i) {
            if (from[static_cast<size_t>(i)] == name) {
                found = i;
                break;
            }
        }
        perm.push_back(found);
    }
    return perm;
}

void S10PolicyRunner::DisplayPolicyInfo() {}

void S10PolicyRunner::OnEnter() {
    run_cnt_ = 0;
    cmd_vel_input_.setZero();
    last_action_eigen.setZero(action_dim);
    tmp_action_eigen.setZero(action_dim);
    motor_p_eigen.setZero(12);
    motor_v_eigen.setZero(motor_num);
}

VecXf S10PolicyRunner::Onnx_infer(VecXf current_observation) {
    const OrtApi* api = ort_impl_->api;
    struct ValueGuard {
        const OrtApi* api;
        OrtValue* val = nullptr;
        ~ValueGuard() {
            if (val) api->ReleaseValue(val);
        }
    };

    ValueGuard input_guard{api, nullptr};
    ort_impl_->CheckStatus(
        api->CreateTensorWithDataAsOrtValue(
            ort_impl_->memory_info,
            current_observation.data(),
            static_cast<size_t>(current_observation.size()) * sizeof(float),
            input_observationShape.data(),
            input_observationShape.size(),
            ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT,
            &input_guard.val),
        "CreateTensorWithDataAsOrtValue");

    ValueGuard output_guard{api, nullptr};
    const OrtValue* input_ptr = input_guard.val;
    ort_impl_->CheckStatus(
        api->Run(
            ort_impl_->session,
            nullptr,
            input_names_,
            &input_ptr,
            1,
            output_names_,
            1,
            &output_guard.val),
        "Run");

    void* raw_data = nullptr;
    ort_impl_->CheckStatus(
        api->GetTensorMutableData(output_guard.val, &raw_data),
        "GetTensorMutableData");

    const float* action_data = static_cast<const float*>(raw_data);
    return VecXf(action_data, action_dim);
}

RobotAction S10PolicyRunner::getRobotAction(const RobotBasicState &ro, const UserCommand &uc) {
    Vec3f base_omgea = ro.base_omega * omega_scale_;
    // ro.base_rot_mat is an orthonormal rotation matrix from RpyToRm(), so transpose == inverse
    Vec3f projected_gravity = ro.base_rot_mat.transpose() * gravity_direction;
    Vec3f cmd = Vec3f(uc.forward_vel_scale * 1.5, uc.side_vel_scale * 0.5, uc.turnning_vel_scale * 0.6);

    for (int i = 0; i < action_dim; ++i) {
        joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
        joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
    }
    joint_pos_rl.segment(12, 4).setZero();

    joint_pos_rl -= dof_default_eigen_policy;
    current_observation_ << base_omgea,
                            projected_gravity,
                            cmd,
                            joint_pos_rl,
                            joint_vel_rl,
                            last_action_eigen;

    current_action_eigen = Onnx_infer(current_observation_);
    last_action_eigen = current_action_eigen;

    if (run_cnt_ < 150) {
        float ratio = run_cnt_ / 150.0;
        current_action_eigen *= ratio;
        robot_action.kp = kp_ * (0.2 + 0.8 * ratio);
        robot_action.kd = kd_ * 1.5;
    } else {
        robot_action.kp = kp_;
        robot_action.kd = kd_;
    }

    for (int i = 0; i < action_dim; ++i) {
        tmp_action_eigen(i) = current_action_eigen(policy2robot_idx[i]);
        tmp_action_eigen(i) *= action_scale_robot[i];
    }
    tmp_action_eigen += dof_default_eigen_robot;

    for (int i = 0; i < 4; ++i) {
        robot_action.goal_joint_pos.segment(i * 4, 3) = tmp_action_eigen.segment(i * 4, 3);
        robot_action.goal_joint_vel(i * 4 + 3) = tmp_action_eigen(i * 4 + 3);
    }

    ++run_cnt_;
    ++time_step;
    return robot_action;
}

void S10PolicyRunner::setDefaultJointPos(const VecXf& pos) {
    dof_pos_default_.setZero(motor_num);
    for (int i = 0; i < motor_num; ++i) {
        dof_pos_default_(i) = pos(i);
    }
}

double S10PolicyRunner::getCurrentTime() {
    clock_gettime(1, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9;
}
