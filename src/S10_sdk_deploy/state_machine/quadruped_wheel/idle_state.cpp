#include "idle_state.hpp"
#include "robot_interface.h"
#include "user_command_interface.h"
#include "basic_function.hpp"

#include <cmath>
#include <cstdio>

namespace qw {
IdleState::IdleState(const RobotName& robot_name, const std::string& state_name,
                     std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {}

void IdleState::GetProprioceptiveData() {
    joint_pos_ = ri_ptr_->GetJointPosition();
    joint_vel_ = ri_ptr_->GetJointVelocity();
    joint_tau_ = ri_ptr_->GetJointTorque();
    rpy_ = ri_ptr_->GetImuRpy();
    acc_ = ri_ptr_->GetImuAcc();
    omg_ = ri_ptr_->GetImuOmega();
}

int IdleState::JointDataNormalCheck() {
    if (joint_pos_.size() != 16 || joint_vel_.size() != 16) return -1;
    for (int i = 0; i < joint_pos_.size(); ++i) {
        if (!std::isfinite(joint_pos_(i)) || !std::isfinite(joint_vel_(i))) return -1;
    }
    return 0;
}

int IdleState::ImuDataNormalCheck() {
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(rpy_(i)) || !std::isfinite(acc_(i)) || !std::isfinite(omg_(i))) return -1;
    }
    return 0;
}

void IdleState::DisplayProprioceptiveInfo() {
    PrintEigenVectorf(joint_pos_);
    PrintEigenVectorf(joint_vel_);
    PrintEigenVectorf(joint_tau_);
    PrintEigenVectorf(rpy_);
    PrintEigenVectorf(acc_);
    PrintEigenVectorf(omg_);
}

void IdleState::DisplayAxisValue() {
    std::printf("rpy: %g, %g, %g\n", Rad2Deg(rpy_(0)), Rad2Deg(rpy_(1)), Rad2Deg(rpy_(2)));
    std::fflush(stdout);
}

void IdleState::PrintEigenVectorf(const VecXf& vec, int width) {
    for (int i = 0; i < vec.size(); ++i) {
        std::printf("%*g ", width > 0 ? width : 0, vec(i));
    }
    std::puts("");
    std::fflush(stdout);
}

void IdleState::OnEnter() {
    joint_normal_flag_ = -1;
    imu_normal_flag_ = -1;
    first_enter_flag_ = true;
    enter_state_time_ = ri_ptr_->GetInterfaceTimeStamp();
    msfb_.UpdateCurrentState(RobotMotionState::WaitingForStand);
    ri_ptr_->SetJointCommand(MatXf::Zero(16, 5));
}

void IdleState::OnExit() {}

void IdleState::Run() {
    GetProprioceptiveData();
    joint_normal_flag_ = JointDataNormalCheck();
    imu_normal_flag_ = ImuDataNormalCheck();
    double now = ri_ptr_->GetInterfaceTimeStamp();
    if (now - last_print_time_ > 1.0) {
        DisplayProprioceptiveInfo();
        last_print_time_ = now;
    }
    ri_ptr_->SetJointCommand(MatXf::Zero(16, 5));
}

bool IdleState::LoseControlJudge() {
    return uc_ptr_->GetUserCommand()->safe_control_mode != 0;
}

StateName IdleState::GetNextStateName() {
    if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) return StateName::kJointDamping;
    if (joint_normal_flag_ != 0 || imu_normal_flag_ != 0) return StateName::kIdle;
    switch (uc_ptr_->GetUserCommand()->target_mode) {
        case uint8_t(RobotMotionState::StandingUp): return StateName::kStandUp;
        case uint8_t(RobotMotionState::LieDown): return StateName::kLieDown;
        case uint8_t(RobotMotionState::JointDamping): return StateName::kJointDamping;
        case uint8_t(RobotMotionState::RLControlMode): return StateName::kStandUp;
        default: return StateName::kIdle;
    }
}
}
