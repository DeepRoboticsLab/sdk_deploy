#include "quadruped_wheel/idle_state.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>

namespace qw {

IdleState::IdleState(const RobotName& robot_name, const std::string& state_name,
                     std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, std::move(data_ptr)) {}

IdleState::~IdleState() = default;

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
        if (std::isnan(joint_pos_(i))) return 1;
        if (joint_pos_(i) > joint_pos_upper(i) + 0.2f) return 2;
        if (joint_pos_(i) < joint_pos_lower(i) - 0.2f) return 3;
        if (std::isnan(joint_vel_(i))) {
            return 4;
        } else {
            if (i % 4 == 3) {
                if (joint_vel_(i) > cp_ptr_->wheel_vel_limit_ + 0.1f) return 5;
            } else {
                if (joint_vel_(i) > cp_ptr_->joint_vel_limit_(i % 4) + 0.1f) return 6;
            }
        }
    }
    return 0;
}

int IdleState::ImuDataNormalCheck() {
    for (int i = 0; i < 3; ++i) {
        if (std::isnan(rpy_(i)) || std::fabs(rpy_(i)) > M_PI) return 1;
        if (std::isnan(omg_(i)) || std::fabs(omg_(i)) > M_PI) return 2;
    }
    if (acc_.norm() < 0.1f * gravity || acc_.norm() > 3.0f * gravity) return 3;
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

void IdleState::PrintEigenVectorf(const VecXf& vec, int width) {
    for (int i = 0; i < vec.size(); ++i) {
        std::cout << std::setw(width)
                  << std::setprecision(3)
                  << std::right
                  << vec(i) << " ";
    }
    std::cout << "\n";
}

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
    if ((ri_ptr_->GetInterfaceTimeStamp() - last_print_time) > 1.0) {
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
    if (joint_normal_flag_ != 0) {
        std::cout << "========== warning ========>> "
                  << "joint status: " << joint_normal_flag_
                  << std::endl;
        return StateName::kIdle;
    }
    if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
        return StateName::kIdle;
    }
    if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::StandingUp)) {
        return StateName::kStandUp;
    }
    return StateName::kIdle;
}

}  // namespace qw
