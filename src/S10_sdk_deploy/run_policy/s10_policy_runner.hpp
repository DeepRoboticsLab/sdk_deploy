#pragma once
#define PI 3.14159265358979323846

#include "policy_runner_base.hpp"
#include "s10_policy_params.hpp"
#include <array>
#include <cmath>
#include <ctime>
#include <onnxruntime_c_api.h>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    VecXf kp_, kd_;
    VecXf dof_default_eigen_policy, dof_default_eigen_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
    VecXf dof_pos_default_;
    timespec system_time;

    const int motor_num = 16;
    const int observation_dim = 57;
    const int action_dim = 16;
    float agent_timestep = 0.02f;
    float current_time = 0.0f;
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
        "fl_wheel_joint", "fr_wheel_joint", "hl_wheel_joint", "hr_wheel_joint"};

    std::vector<float> action_scale_robot = {0.125f, 0.25f, 0.25f, 5.0f,
                                             0.125f, 0.25f, 0.25f, 5.0f,
                                             0.125f, 0.25f, 0.25f, 5.0f,
                                             0.125f, 0.25f, 0.25f, 5.0f};

    const OrtApi* ort_ = nullptr;
    OrtEnv* env_ = nullptr;
    OrtSessionOptions* session_options_ = nullptr;
    OrtSession* session_ = nullptr;
    OrtMemoryInfo* memory_info_ = nullptr;

    std::vector<int> robot2policy_idx, policy2robot_idx;

    const char* input_names_[1] = {"obs"};
    const char* output_names_[1] = {"actions"};
    VecXf command;
    const std::array<int64_t, 2> input_observationShape = {1, observation_dim};

    float time_step = 0.0f;
    int stop_count = 1000;

    void CheckOrt(OrtStatus* status) const {
        if (status != nullptr) {
            std::string msg = ort_->GetErrorMessage(status);
            ort_->ReleaseStatus(status);
            throw std::runtime_error("ONNX Runtime error: " + msg);
        }
    }

public:
    S10PolicyRunner(const std::string& policy_name, const std::string& policy_path)
        : PolicyRunnerBase(policy_name), policy_path_(policy_path) {
        ort_ = OrtGetApiBase()->GetApi(ORT_API_VERSION);
        if (!ort_) {
            throw std::runtime_error("Failed to obtain ONNX Runtime C API");
        }
        CheckOrt(ort_->CreateEnv(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner", &env_));
        CheckOrt(ort_->CreateSessionOptions(&session_options_));
        CheckOrt(ort_->CreateCpuMemoryInfo(OrtArenaAllocator, OrtMemTypeDefault, &memory_info_));

        dof_default_eigen_policy.setZero(action_dim);
        dof_default_eigen_robot.setZero(action_dim);
        dof_default_eigen_policy << 0.05f, -0.35f,  0.65f,
                                   -0.05f, -0.35f,  0.65f,
                                    0.05f,  0.35f, -0.65f,
                                   -0.05f,  0.35f, -0.65f,
                                    0.0f,   0.0f,   0.0f,  0.0f;
        dof_default_eigen_robot << 0.05f, -0.35f,  0.65f, 0.0f,
                                  -0.05f, -0.35f,  0.65f, 0.0f,
                                   0.05f,  0.35f, -0.65f, 0.0f,
                                  -0.05f,  0.35f, -0.65f, 0.0f;
        SetDecimation(4);
        CheckOrt(ort_->SetIntraOpNumThreads(session_options_, 4));
        CheckOrt(ort_->SetSessionGraphOptimizationLevel(session_options_, ORT_ENABLE_EXTENDED));

        if (access(policy_path_.c_str(), F_OK) != 0) {
            std::cerr << "Model file not found: " << policy_path_ << std::endl;
            throw std::runtime_error("Model file missing");
        }

        CheckOrt(ort_->CreateSession(env_, policy_path_.c_str(), session_options_, &session_));

        kp_.setZero(motor_num);
        kd_.setZero(motor_num);
        s10_params::GetPolicyPdGains(kp_.data(), kd_.data());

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

    ~S10PolicyRunner() override {
        if (ort_) {
            if (session_) ort_->ReleaseSession(session_);
            if (memory_info_) ort_->ReleaseMemoryInfo(memory_info_);
            if (session_options_) ort_->ReleaseSessionOptions(session_options_);
            if (env_) ort_->ReleaseEnv(env_);
        }
    }

    std::vector<int> generate_permutation(
        const std::vector<std::string>& from,
        const std::vector<std::string>& to,
        int default_index = 0) {
        std::vector<int> perm;
        perm.reserve(to.size());
        for (const auto& name : to) {
            int found = default_index;
            for (int i = 0; i < static_cast<int>(from.size()); ++i) {
                if (from[i] == name) { found = i; break; }
            }
            perm.push_back(found);
        }
        return perm;
    }

    void DisplayPolicyInfo() override {}

    void OnEnter() override {
        run_cnt_ = 0;
        cmd_vel_input_.setZero();
        last_action_eigen.setZero(action_dim);
        tmp_action_eigen.setZero(action_dim);
        motor_p_eigen.setZero(12);
        motor_v_eigen.setZero(motor_num);
    }

    VecXf Onnx_infer(VecXf current_observation) {
        OrtValue* input_tensor = nullptr;
        CheckOrt(ort_->CreateTensorWithDataAsOrtValue(
            memory_info_,
            current_observation.data(),
            static_cast<size_t>(current_observation.size()) * sizeof(float),
            input_observationShape.data(),
            input_observationShape.size(),
            ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT,
            &input_tensor));

        OrtValue* output_tensor = nullptr;
        OrtStatus* st = ort_->Run(
            session_,
            nullptr,
            input_names_,
            &input_tensor,
            1,
            output_names_,
            1,
            &output_tensor);
        ort_->ReleaseValue(input_tensor);
        CheckOrt(st);

        float* action_data = nullptr;
        st = ort_->GetTensorMutableData(output_tensor, reinterpret_cast<void**>(&action_data));
        if (st != nullptr) {
            ort_->ReleaseValue(output_tensor);
            CheckOrt(st);
        }
        VecXf res(action_data, action_dim);
        ort_->ReleaseValue(output_tensor);
        return res;
    }

    RobotAction getRobotAction(const RobotBasicState& ro, const UserCommand& uc) override {
        Vec3f base_omgea = ro.base_omega * omega_scale_;
        Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
        Vec3f command = Vec3f(uc.forward_vel_scale * 1.5f, uc.side_vel_scale * 0.5f, uc.turnning_vel_scale * 0.6f);

        for (int i = 0; i < action_dim; ++i) {
            joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
            joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
        }
        joint_pos_rl.segment(12, 4).setZero();

        joint_pos_rl -= dof_default_eigen_policy;
        current_observation_ << base_omgea,
                                projected_gravity,
                                command,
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

    void setDefaultJointPos(const VecXf& pos) {
        dof_pos_default_.setZero(motor_num);
        for (int i = 0; i < motor_num; ++i) {
            dof_pos_default_(i) = pos(i);
        }
    }

    double getCurrentTime() {
        clock_gettime(1, &system_time);
        return system_time.tv_sec + system_time.tv_nsec / 1e9;
    }
};
