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
#include <ctime>
#include <cmath>
#include <utility>
#include <deque>
#include <onnxruntime_cxx_api.h>
#include <onnxruntime_c_api.h>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    VecXf kp_, kd_;
    VecXf dof_default_eigen_policy, dof_default_eigen_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
    VecXf dof_pos_default_;
    timespec system_time;

    const int motor_num = 16;
    int observation_dim = 57;
    std::deque<VecXf> sensor_history_;
    const int action_dim = 16;
    double agent_timestep = 0.02;
    float current_time;
    bool is_fallen = true;

    VecXf joint_pos_rl = VecXf(action_dim);// in rl squenece
    VecXf joint_vel_rl = VecXf(action_dim);
    
    const std::string policy_path_;

    float omega_scale_ = 0.25;
    float dof_vel_scale_ = 0.05;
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


    std::vector<float> action_scale_robot = {0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5};


    Ort::SessionOptions session_options_;
    Ort::Session session_{nullptr};
    
    Ort::Env env_;
    std::vector<int> robot2policy_idx, policy2robot_idx;

    const char* input_names_[1] = {"obs"}; // must keep the same as model export
    const char* output_names_[1] = {"actions"};
    VecXf command;
    Ort::MemoryInfo memory_info{nullptr};
    std::array<int64_t, 2> input_observationShape = {1, 57};
    double lateral_elapsed_ = 0.0;
    double lateral_period_ = 1.0;
    double yaw_period_ = 1.0;
    double lateral_transition_ = 2.0;
    double lateral_heading_reference_ = 0.0;
    bool lateral_was_active_ = false;
    bool yaw_phase_enabled_ = false;
    bool reset_on_phase_mode_change_ = false;
    bool last_yaw_mode_ = false;
    bool recovery_enabled_ = false;
    bool preserve_heading_on_recovery_ = false;
    bool recovering_ = false;
    int recovery_settled_ticks_ = 0;
    int recovery_required_ticks_ = 15;
    double recovery_trigger_tilt_ = 0.18;
    double recovery_settle_tilt_ = 0.06;
    double recovery_settle_gyro_ = 0.4;
    double recovery_yaw_trigger_ = 0.3, recovery_yaw_settle_ = 0.22;
    double recovery_raw_blend_margin_ = 0.0;
    double recovery_soft_blend_start_ = 0.0, recovery_soft_blend_stop_ = 0.0;
    double recovery_filter_tau_ = 0.0;
    double recovery_filtered_trigger_ = 0.1;
    double recovery_filtered_settle_ = 0.06;
    bool recovery_filter_lateral_only_ = false;
    Eigen::Vector2d recovery_filtered_gravity_ = Eigen::Vector2d::Zero();
    
    float time_step = 0.;
    int stop_count = 1000;

public:
    S10PolicyRunner(const std::string &policy_name, const std::string &policy_path) :
            PolicyRunnerBase(policy_name), policy_path_(policy_path),env_(ORT_LOGGING_LEVEL_WARNING, "S10PolicyRunner"),
            session_options_{},
            session_{nullptr},
            memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {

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
        session_options_.SetIntraOpNumThreads(4);
        session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
        
        if (access(policy_path_.c_str(), F_OK) != 0) {
            std::cerr << "Model file not found: " << policy_path_ << std::endl;
            throw std::runtime_error("Model file missing");
            }

        // 加载模型
        session_ = Ort::Session(env_, policy_path_.c_str(), session_options_);
        const auto shape = session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        if (shape.size() != 2 || shape[0] != 1 || (shape[1] != 57 && shape[1] != 76 && shape[1] != 589)) {
            throw std::runtime_error("S10 policy requires obs [1,57], [1,76] or history [1,589]");
        }
        observation_dim = static_cast<int>(shape[1]);
        input_observationShape[1] = shape[1];
        if (observation_dim >= 76) {
            Ort::AllocatorWithDefaultOptions allocator;
            const auto metadata = session_.GetModelMetadata();
            if (observation_dim == 589) {
                auto frames = metadata.LookupCustomMetadataMapAllocated("velocity_history_frames", allocator);
                auto layout = metadata.LookupCustomMetadataMapAllocated("history_layout", allocator);
                if (!frames || std::string(frames.get()) != "10" || !layout ||
                    std::string(layout.get()) != "9past57_then_current76") {
                    throw std::runtime_error("History policy requires explicit ten-frame SDK57 layout metadata");
                }
            }
            auto period = metadata.LookupCustomMetadataMapAllocated("phase_period_s", allocator);
            auto transition = metadata.LookupCustomMetadataMapAllocated("phase_transition_s", allocator);
            if (!period || !transition) {
                throw std::runtime_error("Phase policy is missing clock metadata");
            }
            lateral_period_ = std::stod(period.get());
            lateral_transition_ = std::stod(transition.get());
            auto yaw_period = metadata.LookupCustomMetadataMapAllocated("yaw_phase_period_s", allocator);
            yaw_period_ = yaw_period ? std::stod(yaw_period.get()) : lateral_period_;
            auto reset_mode = metadata.LookupCustomMetadataMapAllocated("reset_on_phase_mode_change", allocator);
            reset_on_phase_mode_change_ = reset_mode && std::string(reset_mode.get()) == "1";
            if (!(lateral_period_ >= 0.2 && lateral_period_ <= 5.0 &&
                  lateral_transition_ >= 0.2 && lateral_transition_ <= 5.0 &&
                  yaw_period_ >= 0.2 && yaw_period_ <= 5.0)) {
                throw std::runtime_error("Phase policy clock metadata is out of range");
            }
            auto yaw_flag = metadata.LookupCustomMetadataMapAllocated("yaw_phase_enabled", allocator);
            yaw_phase_enabled_ = yaw_flag && std::string(yaw_flag.get()) == "1";
            auto recovery_flag = metadata.LookupCustomMetadataMapAllocated("recovery_enabled", allocator);
            recovery_enabled_ = recovery_flag && std::string(recovery_flag.get()) == "1";
            auto preserve_heading = metadata.LookupCustomMetadataMapAllocated("preserve_heading_on_recovery", allocator);
            preserve_heading_on_recovery_ = preserve_heading && std::string(preserve_heading.get()) == "1";
            if (recovery_enabled_) {
                auto read = [&](const char* key) {
                    auto value = metadata.LookupCustomMetadataMapAllocated(key, allocator);
                    if (!value) throw std::runtime_error("Missing recovery metadata");
                    return std::stod(value.get());
                };
                recovery_trigger_tilt_ = read("recovery_trigger_tilt");
                recovery_settle_tilt_ = read("recovery_settle_tilt");
                recovery_settle_gyro_ = read("recovery_settle_gyro");
                const double settle_s = read("recovery_settle_s");
                auto optional = [&](const char* key,double fallback) {
                    auto value=metadata.LookupCustomMetadataMapAllocated(key,allocator);
                    return value ? std::stod(value.get()) : fallback;
                };
                recovery_yaw_trigger_=optional("recovery_yaw_trigger_tilt",recovery_trigger_tilt_);
                recovery_yaw_settle_=optional("recovery_yaw_settle_tilt",recovery_settle_tilt_);
                recovery_raw_blend_margin_=optional("recovery_raw_blend_margin",0.0);
                recovery_soft_blend_start_=optional("recovery_soft_blend_start",0.0);
                recovery_soft_blend_stop_=optional("recovery_soft_blend_stop",0.0);
                if (!(recovery_yaw_trigger_>=0.05 && recovery_yaw_trigger_<=0.5 &&
                      recovery_yaw_settle_>0.0 && recovery_yaw_settle_<recovery_yaw_trigger_ &&
                      recovery_raw_blend_margin_>=0.0 && recovery_raw_blend_margin_<=0.2 &&
                      recovery_soft_blend_start_>=0.0 && recovery_soft_blend_stop_>=recovery_soft_blend_start_)) {
                    throw std::runtime_error("Smooth recovery metadata is out of range");
                }
                if (!(recovery_trigger_tilt_ >= 0.05 && recovery_trigger_tilt_ <= 0.5 &&
                      recovery_settle_tilt_ > 0.0 && recovery_settle_tilt_ < recovery_trigger_tilt_ &&
                      recovery_settle_gyro_ > 0.0 && recovery_settle_gyro_ <= 5.0 &&
                      settle_s >= 0.02 && settle_s <= 5.0)) {
                    throw std::runtime_error("Recovery metadata is out of range");
                }
                recovery_required_ticks_ = static_cast<int>(std::round(settle_s / agent_timestep));
                auto filter_tau = metadata.LookupCustomMetadataMapAllocated("recovery_tilt_filter_tau_s", allocator);
                if (filter_tau) {
                    recovery_filter_tau_ = std::stod(filter_tau.get());
                    recovery_filtered_trigger_ = read("recovery_filtered_trigger_tilt");
                    recovery_filtered_settle_ = read("recovery_filtered_settle_tilt");
                    auto lateral_only = metadata.LookupCustomMetadataMapAllocated("recovery_filter_lateral_only", allocator);
                    recovery_filter_lateral_only_ = lateral_only && std::string(lateral_only.get()) == "1";
                    if (!(recovery_filter_tau_ >= 0.05 && recovery_filter_tau_ <= 5.0 &&
                          recovery_filtered_trigger_ >= 0.03 && recovery_filtered_trigger_ <= 0.3 &&
                          recovery_filtered_settle_ > 0.0 && recovery_filtered_settle_ < recovery_filtered_trigger_)) {
                        throw std::runtime_error("Filtered recovery metadata is out of range");
                    }
                }
            }
        }
        kp_ = Vec4f(80, 80, 80, 0.).replicate(4, 1);
        kd_ = Vec4f(2, 2, 2, 0.8).replicate(4, 1);
        
        robot2policy_idx = generate_permutation(robot_order, policy_order);
        policy2robot_idx = generate_permutation(policy_order, robot_order);
        // for (int i = 0; i < action_dim; ++i){
        //     std::cout << "robot2policy_idx[" << i << "]: " << robot2policy_idx[i] << std::endl;
        //     std::cout << "policy2robot_idx[" << i << "]: " << policy2robot_idx[i] << std::endl;
        // }

        robot_action.kp = kp_;
        robot_action.kd = kd_;
        robot_action.tau_ff = VecXf::Zero(motor_num);
        robot_action.goal_joint_pos = VecXf::Zero(motor_num);
        robot_action.goal_joint_vel = VecXf::Zero(motor_num);


        current_observation_.setZero(observation_dim);
        last_action_eigen.setZero(action_dim);
        tmp_action_eigen.setZero(action_dim);
        current_action_eigen.setZero(action_dim);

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
        last_action_eigen.setZero(action_dim);
        tmp_action_eigen.setZero(action_dim);
        motor_p_eigen.setZero(12);
        motor_v_eigen.setZero(motor_num);
        lateral_elapsed_ = 0.0;
        lateral_heading_reference_ = 0.0;
        lateral_was_active_ = false;
        last_yaw_mode_ = false;
        recovering_ = false;
        recovery_settled_ticks_ = 0;
        recovery_filtered_gravity_.setZero();
        sensor_history_.clear();
    }

    int GetObservationDimension() const { return observation_dim; }
    const VecXf& GetLastObservation() const { return current_observation_; }

    VecXf Onnx_infer(VecXf current_observation){
        
        Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info,
            current_observation.data(),
            current_observation.size(),
            input_observationShape.data(), 
            input_observationShape.size()
        );

        std::vector<Ort::Value> inputs;
        inputs.emplace_back(std::move(input_tensor));  // 避免拷贝构造
        
        auto outputs = session_.Run(
            Ort::RunOptions{nullptr},
            input_names_,
            inputs.data(),
            1,
            output_names_,
            1
        );

        float* action_data = outputs[0].GetTensorMutableData<float>();
        Eigen::Map<Eigen::VectorXf> action_map(action_data, action_dim);
        return VecXf(action_map);  // 返回一个Eigen向量的副本
    }

    RobotAction getRobotAction(const RobotBasicState &ro, const UserCommand &uc) {

        Vec3f base_omgea = ro.base_omega * omega_scale_;
        Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
        Vec3f command = Vec3f(uc.forward_vel_scale * 1.5, uc.side_vel_scale * 0.5, uc.turnning_vel_scale * 0.6);

        for (int i = 0; i < action_dim; ++i){
            joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
            joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
        }
        joint_pos_rl.segment(12, 4).setZero();

        joint_pos_rl -= dof_default_eigen_policy;
        current_observation_.head(57)<<base_omgea,
                              projected_gravity, 
                              command, 
                              joint_pos_rl, 
                              joint_vel_rl, 
                              last_action_eigen;

        if (observation_dim >= 76) {
            if (recovery_filter_tau_ > 0.0) {
                const double alpha = agent_timestep / (recovery_filter_tau_ + agent_timestep);
                recovery_filtered_gravity_ += alpha * (projected_gravity.head<2>().cast<double>() - recovery_filtered_gravity_);
            }
            // These are SI commands after the existing joystick/DDS scaling.
            const bool lateral = command(1) > 0.005f && command(1) < 0.15f &&
                                 std::abs(command(0)) < 0.01f && std::abs(command(2)) < 0.01f;
            const bool yaw_mode = yaw_phase_enabled_ && command(2) > 0.005f && command(2) < 0.15f &&
                                  std::abs(command(0)) < 0.01f && std::abs(command(1)) < 0.01f;
            const bool active = run_cnt_ >= 150 && (lateral || yaw_mode);
            const double yaw = std::atan2(ro.base_rot_mat(1, 0), ro.base_rot_mat(0, 0));
            if (!active) {
                lateral_elapsed_ = 0.0;
                lateral_was_active_ = false;
                recovering_ = false;
                recovery_settled_ticks_ = 0;
            } else if (!lateral_was_active_ || (reset_on_phase_mode_change_ && yaw_mode != last_yaw_mode_)) {
                lateral_elapsed_ = 0.0;
                lateral_heading_reference_ = yaw;
                lateral_was_active_ = true;
            } else {
                lateral_elapsed_ += agent_timestep;
                if (yaw_phase_enabled_) lateral_heading_reference_ += command(2) * agent_timestep;
            }
            if (active && recovery_enabled_) {
                const double trigger=yaw_mode ? recovery_yaw_trigger_ : recovery_trigger_tilt_;
                const double settle=yaw_mode ? recovery_yaw_settle_ : recovery_settle_tilt_;
                const double tilt = projected_gravity.head<2>().norm();
                const bool use_filter = recovery_filter_tau_ > 0.0 && (!recovery_filter_lateral_only_ || !yaw_mode);
                const double filtered_tilt = recovery_filtered_gravity_.norm();
                if (tilt > trigger || (use_filter && filtered_tilt > recovery_filtered_trigger_)) {
                    recovering_ = true;
                    recovery_settled_ticks_ = 0;
                }
                if (recovering_) {
                    lateral_elapsed_ = 0.0;
                    if (!preserve_heading_on_recovery_) lateral_heading_reference_ = yaw;
                    const bool quiet = tilt < settle && ro.base_omega.head<2>().norm() < recovery_settle_gyro_ &&
                        (!use_filter || filtered_tilt < recovery_filtered_settle_);
                    recovery_settled_ticks_ = quiet ? recovery_settled_ticks_ + 1 : 0;
                    if (recovery_settled_ticks_ >= recovery_required_ticks_) {
                        recovering_ = false;
                        recovery_settled_ticks_ = 0;
                    }
                }
            }
            last_yaw_mode_ = yaw_mode;
            const double phase = std::fmod(lateral_elapsed_ / (yaw_mode ? yaw_period_ : lateral_period_), 1.0);
            const double progress = std::max(0.0, std::min(1.0, lateral_elapsed_ / lateral_transition_));
            double blend = progress * progress * (3.0 - 2.0 * progress);
            if (recovery_enabled_ && recovery_raw_blend_margin_>0.0) {
                const double trigger=yaw_mode ? recovery_yaw_trigger_ : recovery_trigger_tilt_;
                const double factor=std::max(0.0,std::min(1.0,(trigger-projected_gravity.head<2>().norm())/recovery_raw_blend_margin_));
                blend*=factor*factor*(3.0-2.0*factor);
            }
            if (recovery_enabled_ && recovery_filter_tau_>0.0 && (!recovery_filter_lateral_only_ || !yaw_mode) &&
                recovery_soft_blend_stop_>recovery_soft_blend_start_ && recovery_soft_blend_start_>0.0) {
                const double factor=std::max(0.0,std::min(1.0,(recovery_soft_blend_stop_-recovery_filtered_gravity_.norm())/
                    (recovery_soft_blend_stop_-recovery_soft_blend_start_)));
                blend*=factor*factor*(3.0-2.0*factor);
            }
            const double difference = yaw - lateral_heading_reference_;
            const double heading = active ? std::max(-0.5, std::min(0.5,
                std::atan2(std::sin(difference), std::cos(difference)))) : 0.0;
            current_observation_.segment(57, 3) << static_cast<float>(phase),
                static_cast<float>(blend), static_cast<float>(heading);
            if (ro.joint_tau.size() != motor_num) {
                throw std::runtime_error("Phase policy requires 16 measured joint torques");
            }
            for (int i = 0; i < action_dim; ++i) {
                current_observation_(60 + i) = ro.joint_tau(robot2policy_idx[i]) * 0.02f;
            }
        }

        if (observation_dim == 589) {
            const VecXf frame = current_observation_.head(76);
            if (sensor_history_.empty()) {
                for (int i=0; i<9; ++i) sensor_history_.push_back(frame.head(57));
            }
            for (int i=0; i<9; ++i) current_observation_.segment(i*57,57)=sensor_history_[i];
            current_observation_.tail(76)=frame;
            sensor_history_.pop_front();
            sensor_history_.push_back(frame.head(57));
        }
        current_action_eigen = Onnx_infer(current_observation_);
        last_action_eigen = current_action_eigen;

        if (run_cnt_ < 150){
            float ratio = run_cnt_/ 150.0;
            current_action_eigen *= ratio; 
            robot_action.kp = kp_ * (0.2 + 0.8 * ratio);
            robot_action.kd = kd_ * 1.5;
        }
        else{
            robot_action.kp = kp_;
            robot_action.kd = kd_;
        }

        
        for (int i = 0; i < action_dim; ++i){
            tmp_action_eigen(i) = current_action_eigen(policy2robot_idx[i]);
            tmp_action_eigen(i) *= action_scale_robot[i];
        }
        tmp_action_eigen += dof_default_eigen_robot;
        
        for (int i = 0; i < 4; ++i){
            robot_action.goal_joint_pos.segment(i*4, 3) = tmp_action_eigen.segment(i*4, 3);
            robot_action.goal_joint_vel(i*4+3) = tmp_action_eigen(i*4+3);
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
