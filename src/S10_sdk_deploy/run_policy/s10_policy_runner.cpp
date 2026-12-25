#include "s10_policy_runner.hpp"
#include "s10_policy_params.hpp"

#include <Eigen/LU>
#include <onnxruntime_cxx_api.h>
#include <onnxruntime_c_api.h>
#include <stdexcept>
#include <unistd.h>
#include <unordered_map>

struct S10PolicyRunner::OrtImpl {
    Ort::SessionOptions session_options;
    Ort::Session session{nullptr};
    Ort::Env env;
    Ort::MemoryInfo memory_info{nullptr};
    const char* input_names[1] = {"obs"};
    const char* output_names[1] = {"actions"};
    std::array<int64_t, 2> input_observation_shape;

    explicit OrtImpl(int obs_dim)
        : session_options{},
          session{nullptr},
          env(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner"),
          memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),
          input_observation_shape{1, obs_dim} {}
};

S10PolicyRunner::S10PolicyRunner(const std::string &policy_name, const std::string &policy_path)
    : PolicyRunnerBase(policy_name),
      ort_impl_(std::make_unique<OrtImpl>(observation_dim)),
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
          0.125f, 0.25f, 0.25f, 5.0f,
          0.125f, 0.25f, 0.25f, 5.0f,
          0.125f, 0.25f, 0.25f, 5.0f,
          0.125f, 0.25f, 0.25f, 5.0f} {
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
    ort_impl_->session_options.SetIntraOpNumThreads(4);
    ort_impl_->session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);

    if (access(policy_path_.c_str(), F_OK) != 0) {
        std::cerr << "Model file not found: " << policy_path_ << std::endl;
        throw std::runtime_error("Model file missing");
    }

    ort_impl_->session = Ort::Session(ort_impl_->env, policy_path_.c_str(), ort_impl_->session_options);

    const auto& kp_arr = s10_policy_params::GetLegWheelKp();
    const auto& kd_arr = s10_policy_params::GetLegWheelKd();
    kp_ = Vec4f(kp_arr[0], kp_arr[1], kp_arr[2], kp_arr[3]).replicate(4, 1);
    kd_ = Vec4f(kd_arr[0], kd_arr[1], kd_arr[2], kd_arr[3]).replicate(4, 1);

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

    ort_impl_->memory_info = Ort::MemoryInfo::CreateCpu(
        OrtAllocatorType::OrtArenaAllocator, OrtMemType::OrtMemTypeDefault);
}

S10PolicyRunner::~S10PolicyRunner() = default;

std::vector<int> S10PolicyRunner::generate_permutation(
    const std::vector<std::string>& from,
    const std::vector<std::string>& to,
    int default_index) {
    std::unordered_map<std::string, int> idx_map;
    for (size_t i = 0; i < from.size(); ++i) idx_map[from[i]] = static_cast<int>(i);
    std::vector<int> perm;
    perm.reserve(to.size());
    for (const auto& name : to) {
        auto it = idx_map.find(name);
        perm.push_back(it != idx_map.end() ? it->second : default_index);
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
        ort_impl_->memory_info,
        current_observation.data(),
        current_observation.size(),
        ort_impl_->input_observation_shape.data(),
        ort_impl_->input_observation_shape.size());

    std::vector<Ort::Value> inputs;
    inputs.emplace_back(std::move(input_tensor));

    auto outputs = ort_impl_->session.Run(
        Ort::RunOptions{nullptr},
        ort_impl_->input_names,
        inputs.data(),
        1,
        ort_impl_->output_names,
        1);

    float* action_data = outputs[0].GetTensorMutableData<float>();
    Eigen::Map<Eigen::VectorXf> action_map(action_data, action_dim);
    return VecXf(action_map);
}

RobotAction S10PolicyRunner::getRobotAction(const RobotBasicState &ro, const UserCommand &uc) {
    Vec3f base_omgea = ro.base_omega * omega_scale_;
    Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
    Vec3f command = Vec3f(uc.forward_vel_scale * 1.5f, uc.side_vel_scale * 0.5f, uc.turnning_vel_scale * 0.6f);

    for (int i = 0; i < action_dim; ++i) {
        joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
        joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
    }
    joint_pos_rl.segment(12, 4).setZero();
    joint_pos_rl -= dof_default_eigen_policy;
    current_observation_ << base_omgea, projected_gravity, command, joint_pos_rl, joint_vel_rl, last_action_eigen;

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
        tmp_action_eigen(i) = current_action_eigen(policy2robot_idx[i]) * action_scale_robot[i];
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
    for (int i = 0; i < motor_num; ++i) dof_pos_default_(i) = pos(i);
}

double S10PolicyRunner::getCurrentTime() {
    clock_gettime(1, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9;
}
