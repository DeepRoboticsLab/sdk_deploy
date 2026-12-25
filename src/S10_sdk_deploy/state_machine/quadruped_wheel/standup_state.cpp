#include "quadruped_wheel/standup_state.hpp"
#include <cmath>
#include <iostream>

namespace qw {

void StandUpState::GetRobotJointValue() {
    current_joint_pos_ = ri_ptr_->GetJointPosition();
    current_joint_vel_ = ri_ptr_->GetJointVelocity();
    run_time_ = ri_ptr_->GetInterfaceTimeStamp();
}

void StandUpState::RecordJointData() {
    init_joint_pos_ = current_joint_pos_;
    init_joint_vel_ = current_joint_vel_;
    time_stamp_record_ = run_time_;
}

float StandUpState::GetHipYPosByHeight(float h) {
    float l1 = cp_ptr_->thigh_len_;
    float l2 = cp_ptr_->shank_len_;
    if (std::fabs(h) >= l1 + l2) {
        std::cerr << "error height input" << std::endl;
        return 0;
    }
    float theta = -std::acos((l1 * l1 + h * h - l2 * l2) / (2.f * h * l1));
    theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(1), cp_ptr_->fl_joint_upper_(1));
    return theta;
}

float StandUpState::GetKneePosByHeight(float h) {
    float l1 = cp_ptr_->thigh_len_;
    float l2 = cp_ptr_->shank_len_;
    if (std::fabs(h) >= l1 + l2) {
        std::cerr << "error height input" << std::endl;
        return 0;
    }
    float theta = static_cast<float>(M_PI) - std::acos((l1 * l1 + l2 * l2 - h * h) / (2.f * l1 * l2));
    theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(2), cp_ptr_->fl_joint_upper_(2));
    return theta;
}

StandUpState::StandUpState(const RobotName& robot_name, const std::string& state_name,
                           std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, std::move(data_ptr)),
      stand_duration_(cp_ptr_->stand_duration_) {
    goal_joint_pos_ = Vec4f(init_hipx_pos_, GetHipYPosByHeight(cp_ptr_->pre_height_),
                            GetKneePosByHeight(cp_ptr_->pre_height_), 0.f).replicate(4, 1);
    goal_joint_pos_(4) = -init_hipx_pos_;
    goal_joint_pos_(12) = -init_hipx_pos_;
    goal_joint_pos_(9) = -goal_joint_pos_(9);
    goal_joint_pos_(10) = -goal_joint_pos_(10);
    goal_joint_pos_(13) = -goal_joint_pos_(13);
    goal_joint_pos_(14) = -goal_joint_pos_(14);

    Vec4f one_leg_kp, one_leg_kd;
    one_leg_kp << cp_ptr_->swing_leg_kp_, 0.f;
    one_leg_kd << cp_ptr_->swing_leg_kd_, 0.f;
    kp_ = one_leg_kp.replicate(4, 1);
    kd_ = one_leg_kd.replicate(4, 1);
    joint_cmd_ = MatXf::Zero(16, 5);
    joint_cmd_.col(0) = kp_;
    joint_cmd_.col(2) = kd_;
    stand_duration_ = cp_ptr_->stand_duration_;
}

StandUpState::~StandUpState() = default;

void StandUpState::OnEnter() {
    GetRobotJointValue();
    RecordJointData();
    StateBase::msfb_.UpdateCurrentState(RobotMotionState::StandingUp);
}

void StandUpState::OnExit() {}

void StandUpState::Run() {
    GetRobotJointValue();
    VecXf planning_joint_pos(current_joint_pos_.rows());
    VecXf planning_joint_vel(current_joint_pos_.rows());
    if (run_time_ - time_stamp_record_ <= stand_duration_) {
        for (int i = 0; i < current_joint_pos_.rows(); ++i) {
            planning_joint_pos(i) = GetCubicSplinePos(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0.f,
                                                      static_cast<float>(run_time_ - time_stamp_record_),
                                                      static_cast<float>(stand_duration_));
            planning_joint_vel(i) = GetCubicSplineVel(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0.f,
                                                      static_cast<float>(run_time_ - time_stamp_record_),
                                                      static_cast<float>(stand_duration_));
            if (i % 4 == 3) {
                kd_(i) = 0.f;
            }
        }
    } else {
        float new_time = static_cast<float>(run_time_ - time_stamp_record_ - stand_duration_);
        float dt = 0.005f;
        float plan_height = GetCubicSplinePos(cp_ptr_->pre_height_, 0.f, cp_ptr_->stand_height_, 0.f,
                                              new_time, static_cast<float>(stand_duration_));
        float plan_height_next = GetCubicSplinePos(cp_ptr_->pre_height_, 0.f, cp_ptr_->stand_height_, 0.f,
                                                   new_time + dt, static_cast<float>(stand_duration_));
        float hipy_pos = GetHipYPosByHeight(plan_height);
        float hipy_vel = (GetHipYPosByHeight(plan_height_next) - hipy_pos) / dt;
        float knee_pos = GetKneePosByHeight(plan_height);
        float knee_vel = (GetKneePosByHeight(plan_height_next) - knee_pos) / dt;
        planning_joint_pos = Vec4f(init_hipx_pos_, hipy_pos, knee_pos, 0.f).replicate(4, 1);
        planning_joint_pos(4) = -init_hipx_pos_;
        planning_joint_pos(12) = -init_hipx_pos_;

        planning_joint_vel = Vec4f(0.f, hipy_vel, knee_vel, 0.f).replicate(4, 1);

        planning_joint_pos(9) = -planning_joint_pos(9);
        planning_joint_pos(10) = -planning_joint_pos(10);
        planning_joint_pos(13) = -planning_joint_pos(13);
        planning_joint_pos(14) = -planning_joint_pos(14);
        planning_joint_vel(9) = -planning_joint_vel(9);
        planning_joint_vel(10) = -planning_joint_vel(10);
        planning_joint_vel(13) = -planning_joint_vel(13);
        planning_joint_vel(14) = -planning_joint_vel(14);

        for (int i = 3; i < 16; i += 4) {
            kd_(i) = set_wheel_kd_;
        }
    }

    joint_cmd_.col(1) = planning_joint_pos;
    joint_cmd_.col(3) = planning_joint_vel;
    joint_cmd_.col(2) = kd_;
    ri_ptr_->SetJointCommand(joint_cmd_);
}

bool StandUpState::LoseControlJudge() {
    if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) return true;
    return false;
}

StateName StandUpState::GetNextStateName() {
    if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) return StateName::kJointDamping;
    if (run_time_ - time_stamp_record_ <= 2. * stand_duration_) {
        return StateName::kStandUp;
    } else {
        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::RLControlMode)) {
            return StateName::kRLControl;
        } else if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::LieDown)) {
            return StateName::kLieDown;
        }
    }
    return StateName::kStandUp;
}

}  // namespace qw
