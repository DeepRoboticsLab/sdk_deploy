#include "quadruped_wheel/idle_state.hpp"
#include "quadruped_wheel/joint_damping_state.hpp"
#include "quadruped_wheel/liedown_state.hpp"
#include "quadruped_wheel/standup_state.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>

namespace interface {
uint8_t UserCommandInterface::GetCurrentMotionState() const {
    return msfb_->GetCurrentState();
}
}  // namespace interface

namespace qw {

// ==================== IdleState ====================

void IdleState::GetProprioceptiveData() {
    joint_pos_ = ri_ptr_->GetJointPosition();
    joint_vel_ = ri_ptr_->GetJointVelocity();
    joint_tau_ = ri_ptr_->GetJointTorque();
    rpy_ = ri_ptr_->GetImuRpy();
    acc_ = ri_ptr_->GetImuAcc();
    omg_ = ri_ptr_->GetImuOmega();
}

int IdleState::JointDataNormalCheck() {
    VecXf joint_pos_lower(16), joint_pos_upper(16);
    Vec4f fl_lower, fl_upper;
    fl_lower << cp_ptr_->fl_joint_lower_, -INFINITY;
    fl_upper << cp_ptr_->fl_joint_upper_, INFINITY;
    Vec4f fr_lower(-fl_upper(0), fl_lower(1), fl_lower(2), -INFINITY);
    Vec4f fr_upper(-fl_lower(0), fl_upper(1), fl_upper(2), INFINITY);
    joint_pos_lower << fl_lower, fr_lower, fl_lower, fr_lower;
    joint_pos_upper << fl_upper, fr_upper, fl_upper, fr_upper;
    for (int i = 0; i < 16; ++i) {
        if (std::isnan(joint_pos_(i))) {
            return 1;
        }
        if (joint_pos_(i) > joint_pos_upper(i) + 0.2) {
            return 2;
        }
        if (joint_pos_(i) < joint_pos_lower(i) - 0.2) {
            return 3;
        }
        if (std::isnan(joint_vel_(i))) {
            return 4;
        } else {
            if (i % 4 == 3) {
                if (joint_vel_(i) > cp_ptr_->wheel_vel_limit_ + 0.1) return 5;
            } else {
                if (joint_vel_(i) > cp_ptr_->joint_vel_limit_(i % 4) + 0.1) return 6;
            }
        }
    }
    return 0;
}

int IdleState::ImuDataNormalCheck() {
    for (int i = 0; i < 3; ++i) {
        if (std::isnan(rpy_(i)) || fabs(rpy_(i)) > M_PI) {
            return 1;
        }
        if (std::isnan(omg_(i)) || fabs(omg_(i)) > M_PI) {
            return 2;
        }
    }
    if (acc_.norm() < 0.1 * gravity || acc_.norm() > 3.0 * gravity) {
        return 3;
    }
    return 0;
}

void IdleState::DisplayProprioceptiveInfo() {
    std::cout << "Joint Data: \n";
    std::cout << "FL pos: ";
    PrintEigenVectorf(joint_pos_.segment(0, 4));
    std::cout << "FR pos: ";
    PrintEigenVectorf(joint_pos_.segment(4, 4));
    std::cout << "HL pos: ";
    PrintEigenVectorf(joint_pos_.segment(8, 4));
    std::cout << "HR pos: ";
    PrintEigenVectorf(joint_pos_.segment(12, 4));
    std::cout << "vel: ";
    PrintEigenVectorf(joint_vel_);
    std::cout << "tau: ";
    PrintEigenVectorf(joint_tau_);
    std::cout << "Imu Data: \n";
    std::cout << "rpy: " << rpy_.transpose() << std::endl;
    std::cout << "acc: " << acc_.transpose() << std::endl;
    std::cout << "omg: " << omg_.transpose() << std::endl;
}

void IdleState::DisplayAxisValue() {
    auto cmd = uc_ptr_->GetUserCommand();
    std::cout << "User Command Input: \n";
    std::cout << "axis value:  " << cmd->forward_vel_scale << " "
              << cmd->side_vel_scale << " "
              << cmd->turnning_vel_scale << std::endl;
    std::cout << "target mode: " << int(cmd->target_mode) << std::endl;
}

void IdleState::PrintEigenVectorf(const VecXf &vec, int width) {
    for (int i = 0; i < vec.size(); ++i) {
        std::cout << std::setw(width)
                  << std::setprecision(3)
                  << std::right
                  << vec(i) << " ";
    }
    std::cout << "\n";
}

IdleState::IdleState(const RobotName &robot_name, const std::string &state_name,
                     std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {}

IdleState::~IdleState() {}

void IdleState::OnEnter() {
    StateBase::msfb_.UpdateCurrentState(RobotMotionState::WaitingForStand);
    enter_state_time_ = ri_ptr_->GetInterfaceTimeStamp();
}

void IdleState::OnExit() {
    first_enter_flag_ = false;
}

void IdleState::Run() {
    GetProprioceptiveData();
    joint_normal_flag_ = JointDataNormalCheck();
    if (((ri_ptr_->GetInterfaceTimeStamp() - last_print_time) > 1)) {
        DisplayProprioceptiveInfo();
        DisplayAxisValue();
        last_print_time = ri_ptr_->GetInterfaceTimeStamp();
    }
    MatXf cmd = MatXf::Zero(16, 5);
    ri_ptr_->SetJointCommand(cmd);
}

bool IdleState::LoseControlJudge() {
    return false;
}

StateName IdleState::GetNextStateName() {
    if ((joint_normal_flag_ != 0)) {
        std::cout << "========== warning ========>> "
                  << "joint status: " << joint_normal_flag_
                  << std::endl;
        return StateName::kIdle;
    }
    if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
        return StateName::kIdle;
    }

    if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::StandingUp))
        return StateName::kStandUp;
    return StateName::kIdle;
}

// ==================== JointDampingState ====================

JointDampingState::JointDampingState(const RobotName& robot_name, const std::string& state_name,
                                     std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
    Vec4f one_leg_kd;
    one_leg_kd << cp_ptr_->swing_leg_kd_, 1.;
    VecXf kd_ = one_leg_kd.replicate(4, 1);
    joint_cmd_ = MatXf::Zero(16, 5);
    joint_cmd_.col(2) = kd_;
}

JointDampingState::~JointDampingState() {}

void JointDampingState::OnEnter() {
    time_record_ = ri_ptr_->GetInterfaceTimeStamp();
    run_time_ = ri_ptr_->GetInterfaceTimeStamp();
    msfb_.UpdateCurrentState(RobotMotionState::JointDamping);
}

void JointDampingState::OnExit() {}

void JointDampingState::Run() {
    run_time_ = ri_ptr_->GetInterfaceTimeStamp();
    ri_ptr_->SetJointCommand(joint_cmd_);
}

bool JointDampingState::LoseControlJudge() {
    return false;
}

StateName JointDampingState::GetNextStateName() {
    if (run_time_ - time_record_ < 3.) {
        return StateName::kJointDamping;
    }
    return StateName::kIdle;
}

// ==================== LieDownState ====================

void LieDownState::GetRobotJointValue() {
    current_joint_pos_ = ri_ptr_->GetJointPosition();
    current_joint_vel_ = ri_ptr_->GetJointVelocity();
    run_time_ = ri_ptr_->GetInterfaceTimeStamp();
}

void LieDownState::RecordJointData() {
    init_joint_pos_ = current_joint_pos_;
    init_joint_vel_ = current_joint_vel_;
    time_stamp_record_ = run_time_;
}

float LieDownState::GetHipYPosByHeight(float h) {
    float l1 = cp_ptr_->thigh_len_;
    float l2 = cp_ptr_->shank_len_;
    float default_pos = (cp_ptr_->fl_joint_lower_(1) + cp_ptr_->fl_joint_upper_(1)) / 2.;
    (void)default_pos;
    if (fabs(h) >= l1 + l2) {
        std::cerr << "error height input" << std::endl;
        return 0;
    }
    float theta = -acos((l1 * l1 + h * h - l2 * l2) / (2. * h * l1));
    LimitNumber(theta, cp_ptr_->fl_joint_lower_(1), cp_ptr_->fl_joint_upper_(1));
    return theta;
}

float LieDownState::GetKneePosByHeight(float h) {
    float l1 = cp_ptr_->thigh_len_;
    float l2 = cp_ptr_->shank_len_;
    float default_pos = (cp_ptr_->fl_joint_lower_(2) + cp_ptr_->fl_joint_upper_(2)) / 2.;
    (void)default_pos;
    if (fabs(h) >= l1 + l2) {
        std::cerr << "error height input" << std::endl;
        return 0;
    }
    float theta = M_PI - acos((l1 * l1 + l2 * l2 - h * h) / (2 * l1 * l2));
    LimitNumber(theta, cp_ptr_->fl_joint_lower_(2), cp_ptr_->fl_joint_upper_(2));
    return theta;
}

LieDownState::LieDownState(const RobotName& robot_name, const std::string& state_name,
                           std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
    init_joint_pos_ = VecXf::Zero(16);
    init_joint_vel_ = VecXf::Zero(16);
    current_joint_pos_ = VecXf::Zero(16);
    current_joint_vel_ = VecXf::Zero(16);

    goal_joint_pos_ = Vec4f(init_hipx_pos_, GetHipYPosByHeight(cp_ptr_->pre_height_),
                            GetKneePosByHeight(cp_ptr_->pre_height_), 0).replicate(4, 1);
    goal_joint_pos_(4) = -init_hipx_pos_;
    goal_joint_pos_(12) = -init_hipx_pos_;

    goal_joint_pos_(9) = -goal_joint_pos_(9);
    goal_joint_pos_(10) = -goal_joint_pos_(10);
    goal_joint_pos_(13) = -goal_joint_pos_(13);
    goal_joint_pos_(14) = -goal_joint_pos_(14);

    Vec4f one_leg_kp, one_leg_kd;
    one_leg_kp << cp_ptr_->swing_leg_kp_, 0;
    one_leg_kd << cp_ptr_->swing_leg_kd_, 1;
    kp_ = one_leg_kp.replicate(4, 1);
    kd_ = one_leg_kd.replicate(4, 1);
    liedown_duration_ = cp_ptr_->liedown_duration_;
}

LieDownState::~LieDownState() {}

void LieDownState::OnEnter() {
    joint_cmd_ = MatXf::Zero(16, 5);
    joint_cmd_.col(0) = kp_;
    joint_cmd_.col(2) = kd_;
    GetRobotJointValue();
    RecordJointData();
    StateBase::msfb_.UpdateCurrentState(RobotMotionState::LieDown);
}

void LieDownState::OnExit() {}

void LieDownState::Run() {
    GetRobotJointValue();
    VecXf planning_joint_pos(current_joint_pos_.rows());
    VecXf planning_joint_vel(current_joint_pos_.rows());
    if (run_time_ - time_stamp_record_ <= liedown_duration_) {
        for (int i = 0; i < current_joint_pos_.rows(); ++i) {
            planning_joint_pos(i) = GetCubicSplinePos(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0,
                                                      run_time_ - time_stamp_record_, liedown_duration_);
            planning_joint_vel(i) = GetCubicSplineVel(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0,
                                                      run_time_ - time_stamp_record_, liedown_duration_);
            if (i % 4 == 3) {
                planning_joint_vel(i) = 0.0;
            }
        }

        joint_cmd_.col(1) = planning_joint_pos;
        joint_cmd_.col(3) = planning_joint_vel;
        joint_cmd_.col(2) = kd_;
        ri_ptr_->SetJointCommand(joint_cmd_);
    } else if (run_time_ - time_stamp_record_ <= 2.0 * liedown_duration_) {
        joint_cmd_ = MatXf::Zero(16, 5);
        joint_cmd_.col(2) = kd_;
        ri_ptr_->SetJointCommand(joint_cmd_);
    } else {
        joint_cmd_ = MatXf::Zero(16, 5);
        ri_ptr_->SetJointCommand(joint_cmd_);
    }
}

bool LieDownState::LoseControlJudge() {
    if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) return true;
    return false;
}

StateName LieDownState::GetNextStateName() {
    if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
        return StateName::kJointDamping;
    }

    if (run_time_ - time_stamp_record_ <= 2. * liedown_duration_) {
        return StateName::kLieDown;
    } else {
        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::StandingUp)) {
            return StateName::kStandUp;
        }
    }
    return StateName::kLieDown;
}

// ==================== StandUpState ====================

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
    float default_pos = (cp_ptr_->fl_joint_lower_(1) + cp_ptr_->fl_joint_upper_(1)) / 2.;
    (void)default_pos;
    if (fabs(h) >= l1 + l2) {
        std::cerr << "error height input" << std::endl;
        return 0;
    }
    float theta = -acos((l1 * l1 + h * h - l2 * l2) / (2. * h * l1));
    theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(1), cp_ptr_->fl_joint_upper_(1));
    return theta;
}

float StandUpState::GetKneePosByHeight(float h) {
    float l1 = cp_ptr_->thigh_len_;
    float l2 = cp_ptr_->shank_len_;
    float default_pos = (cp_ptr_->fl_joint_lower_(2) + cp_ptr_->fl_joint_upper_(2)) / 2.;
    (void)default_pos;
    if (fabs(h) >= l1 + l2) {
        std::cerr << "error height input" << std::endl;
        return 0;
    }
    float theta = M_PI - acos((l1 * l1 + l2 * l2 - h * h) / (2 * l1 * l2));
    theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(2), cp_ptr_->fl_joint_upper_(2));
    return theta;
}

StandUpState::StandUpState(const RobotName& robot_name, const std::string& state_name,
                           std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
    goal_joint_pos_ = Vec4f(init_hipx_pos_, GetHipYPosByHeight(cp_ptr_->pre_height_),
                            GetKneePosByHeight(cp_ptr_->pre_height_), 0).replicate(4, 1);
    goal_joint_pos_(4) = -init_hipx_pos_;
    goal_joint_pos_(12) = -init_hipx_pos_;
    goal_joint_pos_(9) = -goal_joint_pos_(9);
    goal_joint_pos_(10) = -goal_joint_pos_(10);
    goal_joint_pos_(13) = -goal_joint_pos_(13);
    goal_joint_pos_(14) = -goal_joint_pos_(14);

    Vec4f one_leg_kp, one_leg_kd;
    one_leg_kp << cp_ptr_->swing_leg_kp_, 0;
    one_leg_kd << cp_ptr_->swing_leg_kd_, 0;
    kp_ = one_leg_kp.replicate(4, 1);
    kd_ = one_leg_kd.replicate(4, 1);
    joint_cmd_ = MatXf::Zero(16, 5);
    joint_cmd_.col(0) = kp_;
    joint_cmd_.col(2) = kd_;
    stand_duration_ = cp_ptr_->stand_duration_;
}

StandUpState::~StandUpState() {}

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
            planning_joint_pos(i) = GetCubicSplinePos(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0,
                                                      run_time_ - time_stamp_record_, stand_duration_);
            planning_joint_vel(i) = GetCubicSplineVel(init_joint_pos_(i), init_joint_vel_(i), goal_joint_pos_(i), 0,
                                                      run_time_ - time_stamp_record_, stand_duration_);
            if (i % 4 == 3) {
                kd_(i) = 0;
            }
        }
    } else {
        float new_time = run_time_ - time_stamp_record_ - stand_duration_;
        float dt = 0.005;
        float plan_height = GetCubicSplinePos(cp_ptr_->pre_height_, 0, cp_ptr_->stand_height_, 0,
                                              new_time, stand_duration_);
        float plan_height_next = GetCubicSplinePos(cp_ptr_->pre_height_, 0, cp_ptr_->stand_height_, 0,
                                                   new_time + dt, stand_duration_);
        float hipy_pos = GetHipYPosByHeight(plan_height);
        float hipy_vel = (GetHipYPosByHeight(plan_height_next) - hipy_pos) / dt;
        float knee_pos = GetKneePosByHeight(plan_height);
        float knee_vel = (GetKneePosByHeight(plan_height_next) - knee_pos) / dt;
        planning_joint_pos = Vec4f(init_hipx_pos_, hipy_pos, knee_pos, 0).replicate(4, 1);
        planning_joint_pos(4) = -init_hipx_pos_;
        planning_joint_pos(12) = -init_hipx_pos_;

        planning_joint_vel = Vec4f(0, hipy_vel, knee_vel, 0).replicate(4, 1);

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
