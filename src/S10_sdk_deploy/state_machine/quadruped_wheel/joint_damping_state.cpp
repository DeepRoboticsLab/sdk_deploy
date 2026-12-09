#include "joint_damping_state.hpp"

#include "control_parameters.h"
#include "robot_interface.h"
#include "user_command_interface.h"

namespace qw {

JointDampingState::JointDampingState(const RobotName& robot_name, const std::string& state_name,
    std::shared_ptr<ControllerData> data_ptr):StateBase(robot_name, state_name, data_ptr){
    Vec4f one_leg_kd;
    one_leg_kd << cp_ptr_->swing_leg_kd_, 1.;
    VecXf kd_ = one_leg_kd.replicate(4, 1);
    joint_cmd_ = MatXf::Zero(16, 5);
    joint_cmd_.col(2) = kd_;
}

JointDampingState::~JointDampingState() = default;

void JointDampingState::OnEnter() {
    time_record_ = ri_ptr_->GetInterfaceTimeStamp();
    run_time_ = ri_ptr_->GetInterfaceTimeStamp();
    msfb_.UpdateCurrentState(RobotMotionState::JointDamping);
}

void JointDampingState::OnExit() {
}

void JointDampingState::Run() {
    run_time_ = ri_ptr_->GetInterfaceTimeStamp();
    ri_ptr_->SetJointCommand(joint_cmd_);
}

bool JointDampingState::LoseControlJudge() {
    return false;
}

StateName JointDampingState::GetNextStateName() {
    if(run_time_ - time_record_ < 3.){
        return StateName::kJointDamping;
    }
    return StateName::kIdle;
}

} // namespace qw
