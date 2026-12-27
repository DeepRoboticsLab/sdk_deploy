/**
 * @file s10_policy_runner.cpp
 * @brief Out-of-line implementation of S10PolicyRunner (official ONNX Runtime C++ API + Eigen)
 */
#include "s10_policy_runner.hpp"
#include "s10_policy_gains.hpp"

#include <onnxruntime_cxx_api.h>
#include <onnxruntime_c_api.h>
#include <stdexcept>
#include <unordered_map>

struct S10PolicyRunner::OrtContext {
    Ort::SessionOptions session_options{};
    Ort::Session session{nullptr};
    Ort::Env env;
    Ort::MemoryInfo memory_info{nullptr};

    OrtContext()
        : env(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner"),
          memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {}
};

S10PolicyRunner::S10PolicyRunner(const std::string &policy_name, const std::string &policy_path)
    : PolicyRunnerBase(policy_name),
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
      action_scale_robot{0.125, 0.25, 0.25, 5,
                         0.125, 0.25, 0.25, 5,
                         0.125, 0.25, 0.25, 5,
                         0.125, 0.25, 0.25, 5},
      ort_(std::make_unique<OrtContext>()) {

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
    ort_->session_options.SetIntraOpNumThreads(4);
    ort_->session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);

    if (access(policy_path_.c_str(), F_OK) != 0) {
        std::cerr << "Model file not found: " << policy_path_ << std::endl;
        throw std::runtime_error("Model file missing");
    }

    // 加载模型
    ort_->session = Ort::Session(ort_->env, policy_path_.c_str(), ort_->session_options);

    const auto gains = s10_policy::GetS10PolicyGains();
    kp_ = Vec4f(gains.kp_per_leg[0], gains.kp_per_leg[1], gains.kp_per_leg[2], gains.kp_per_leg[3]).replicate(4, 1);
    kd_ = Vec4f(gains.kd_per_leg[0], gains.kd_per_leg[1], gains.kd_per_leg[2], gains.kd_per_leg[3]).replicate(4, 1);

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

    ort_->memory_info = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator, OrtMemType::OrtMemTypeDefault);
}

S10PolicyRunner::~S10PolicyRunner() = default;

std::vector<int> S10PolicyRunner::generate_permutation(
    const std::vector<std::string>& from,
    const std::vector<std::string>& to,
    int default_index) {
    std::unordered_map<std::string, int> idx_map;
    for (int i = 0; i < static_cast<int>(from.size()); ++i) {
        idx_map[from[i]] = i;
    }

    std::vector<int> perm;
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
    last_action_eigen.setZero(action_dim);
    tmp_action_eigen.setZero(action_dim);
    motor_p_eigen.setZero(12);
    motor_v_eigen.setZero(motor_num);
}

VecXf S10PolicyRunner::Onnx_infer(VecXf current_observation) {
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        ort_->memory_info,
        current_observation.data(),
        current_observation.size(),
        input_observationShape.data(),
        input_observationShape.size()
    );

    std::vector<Ort::Value> inputs;
    inputs.emplace_back(std::move(input_tensor));

    auto outputs = ort_->session.Run(
        Ort::RunOptions{nullptr},
        input_names_,
        inputs.data(),
        1,
        output_names_,
        1
    );

    float* action_data = outputs[0].GetTensorMutableData<float>();
    Eigen::Map<Eigen::VectorXf> action_map(action_data, action_dim);
    return VecXf(action_map);
}

RobotAction S10PolicyRunner::getRobotAction(const RobotBasicState &ro, const UserCommand &uc) {
    Vec3f base_omgea = ro.base_omega * omega_scale_;
    Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
    Vec3f command = Vec3f(uc.forward_vel_scale * 1.5, uc.side_vel_scale * 0.5, uc.turnning_vel_scale * 0.6);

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
