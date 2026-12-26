#include "s10_policy_runner.hpp"
#include "s10_policy_params.hpp"
#include <cmath>
#include <iostream>
#include <onnxruntime_c_api.h>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <unordered_map>
#include <utility>

struct S10PolicyRunner::OrtImpl {
    const OrtApi* api = nullptr;
    OrtEnv* env = nullptr;
    OrtSessionOptions* session_options = nullptr;
    OrtSession* session = nullptr;
    OrtMemoryInfo* memory_info = nullptr;
    const char* input_names[1] = {"obs"};
    const char* output_names[1] = {"actions"};
    const std::array<int64_t, 2> input_observation_shape;

    void CheckStatus(OrtStatus* status, const char* context) const {
        if (status != nullptr) {
            std::string msg = api->GetErrorMessage(status);
            api->ReleaseStatus(status);
            throw std::runtime_error(std::string("[ONNXRuntime] ") + context + ": " + msg);
        }
    }

    explicit OrtImpl(int obs_dim)
        : api(OrtGetApiBase()->GetApi(ORT_API_VERSION)),
          input_observation_shape{1, obs_dim} {
        if (api == nullptr) {
            throw std::runtime_error("Failed to acquire OrtApi");
        }
        CheckStatus(api->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner", &env), "CreateEnv");
        CheckStatus(api->CreateSessionOptions(&session_options), "CreateSessionOptions");
        CheckStatus(api->SetIntraOpNumThreads(session_options, 4), "SetIntraOpNumThreads");
        CheckStatus(api->SetSessionGraphOptimizationLevel(
                        session_options, GraphOptimizationLevel::ORT_ENABLE_EXTENDED),
                    "SetSessionGraphOptimizationLevel");
        CheckStatus(api->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &memory_info),
                    "CreateCpuMemoryInfo");
    }

    ~OrtImpl() {
        if (api != nullptr) {
            if (session != nullptr) api->ReleaseSession(session);
            if (memory_info != nullptr) api->ReleaseMemoryInfo(memory_info);
            if (session_options != nullptr) api->ReleaseSessionOptions(session_options);
            if (env != nullptr) api->ReleaseEnv(env);
        }
    }
};

S10PolicyRunner::S10PolicyRunner(const std::string& policy_name, const std::string& policy_path)
    : PolicyRunnerBase(policy_name),
      ort_(std::make_unique<OrtImpl>(observation_dim)),
      policy_path_(policy_path),
      robot_order{
          "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint", "fl_wheel_joint",
          "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint", "fr_wheel_joint",
          "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint", "hl_wheel_joint",
          "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint", "hr_wheel_joint"},
      policy_order{
          "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint",
          "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint",
          "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint",
          "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint",
          "fl_wheel_joint", "fr_wheel_joint", "hl_wheel_joint", "hr_wheel_joint"},
      action_scale_robot{
          0.125f, 0.25f, 0.25f, 5.f,
          0.125f, 0.25f, 0.25f, 5.f,
          0.125f, 0.25f, 0.25f, 5.f,
          0.125f, 0.25f, 0.25f, 5.f} {
    dof_default_eigen_policy.setZero(action_dim);
    dof_default_eigen_robot.setZero(action_dim);
    dof_default_eigen_policy << 0.05f, -0.35f,  0.65f,
                               -0.05f, -0.35f,  0.65f,
                                0.05f,  0.35f, -0.65f,
                               -0.05f,  0.35f, -0.65f,
                                0.0f,   0.0f,   0.0f, 0.0f;
    dof_default_eigen_robot << 0.05f, -0.35f,  0.65f, 0.0f,
                              -0.05f, -0.35f,  0.65f, 0.0f,
                               0.05f,  0.35f, -0.65f, 0.0f,
                              -0.05f,  0.35f, -0.65f, 0.0f;
    SetDecimation(4);

    if (access(policy_path_.c_str(), F_OK) != 0) {
        std::cerr << "Model file not found: " << policy_path_ << std::endl;
        throw std::runtime_error("Model file missing");
    }

    ort_->CheckStatus(
        ort_->api->CreateSession(ort_->env, policy_path_.c_str(), ort_->session_options, &ort_->session),
        "CreateSession");

    const auto& gains = s10_policy::GetS10PolicyGainParams();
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

void S10PolicyRunner::DisplayPolicyInfo() {
    std::cout << "[S10PolicyRunner] policy=" << policy_name_
              << " kp=[" << kp_(0) << ", " << kp_(1) << ", " << kp_(2) << ", " << kp_(3) << "]"
              << " kd=[" << kd_(0) << ", " << kd_(1) << ", " << kd_(2) << ", " << kd_(3) << "]"
              << std::endl;
}

void S10PolicyRunner::OnEnter() {
    run_cnt_ = 0;
    cmd_vel_input_.setZero();
    last_action_eigen.setZero(action_dim);
    tmp_action_eigen.setZero(action_dim);
    motor_p_eigen.setZero(12);
    motor_v_eigen.setZero(motor_num);
}

VecXf S10PolicyRunner::Onnx_infer(VecXf current_observation) {
    OrtValue* input_tensor = nullptr;
    ort_->CheckStatus(
        ort_->api->CreateTensorWithDataAsOrtValue(
            ort_->memory_info,
            current_observation.data(),
            static_cast<size_t>(current_observation.size()) * sizeof(float),
            ort_->input_observation_shape.data(),
            ort_->input_observation_shape.size(),
            ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT,
            &input_tensor),
        "CreateTensorWithDataAsOrtValue");

    const OrtValue* inputs[1] = {input_tensor};
    OrtValue* outputs[1] = {nullptr};
    OrtStatus* run_status = ort_->api->Run(
        ort_->session,
        nullptr,
        ort_->input_names,
        inputs,
        1,
        ort_->output_names,
        1,
        outputs);
    ort_->api->ReleaseValue(input_tensor);
    ort_->CheckStatus(run_status, "Run");

    float* action_data = nullptr;
    OrtStatus* data_status = ort_->api->GetTensorMutableData(outputs[0], reinterpret_cast<void**>(&action_data));
    if (data_status != nullptr) {
        ort_->api->ReleaseValue(outputs[0]);
        ort_->CheckStatus(data_status, "GetTensorMutableData");
    }
    Eigen::Map<Eigen::VectorXf> action_map(action_data, action_dim);
    VecXf result(action_map);
    ort_->api->ReleaseValue(outputs[0]);
    return result;
}

RobotAction S10PolicyRunner::getRobotAction(const RobotBasicState& ro, const UserCommand& uc) {
    Vec3f base_omgea = ro.base_omega * omega_scale_;
    // base_rot_mat is an SO(3) rotation matrix so transpose() == inverse()
    Vec3f projected_gravity_local = ro.base_rot_mat.transpose() * gravity_direction;
    Vec3f cmd = Vec3f(uc.forward_vel_scale * 1.5f, uc.side_vel_scale * 0.5f, uc.turnning_vel_scale * 0.6f);

    for (int i = 0; i < action_dim; ++i) {
        joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
        joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
    }
    joint_pos_rl.segment(12, 4).setZero();

    joint_pos_rl -= dof_default_eigen_policy;
    current_observation_ << base_omgea,
                            projected_gravity_local,
                            cmd,
                            joint_pos_rl,
                            joint_vel_rl,
                            last_action_eigen;

    current_action_eigen = Onnx_infer(current_observation_);
    last_action_eigen = current_action_eigen;

    if (run_cnt_ < 150) {
        float ratio = run_cnt_ / 150.0f;
        current_action_eigen *= ratio;
        robot_action.kp = kp_ * (0.2f + 0.8f * ratio);
        robot_action.kd = kd_ * 1.5f;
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
    clock_gettime(CLOCK_MONOTONIC, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9;
}
