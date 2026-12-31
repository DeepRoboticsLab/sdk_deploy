/**
 * @file qw_state_machine.cpp
 * @brief Out-of-line implementation of QwStateMachine (balanced 3-group Eigen Unity split)
 */
#include "quadruped_wheel/qw_state_machine.hpp"
#include "quadruped_wheel/idle_state.hpp"
#include "quadruped_wheel/joint_damping_state.hpp"
#include "hardware/s10_interface.hpp"
#include "gamepad_interface.hpp"
#include "dds_command_interface.hpp"

namespace interface {

uint8_t GetMotionFeedbackCurrentState(MotionStateFeedback* msfb) {
    return msfb ? msfb->GetCurrentState() : 0;
}

}  // namespace interface

namespace qw {

std::shared_ptr<interface::UserCommandInterface> MakeKeyboardInterface(RobotName robot_name);
std::shared_ptr<UdpServer> MakeUdpServer(GamepadInterface* gp_ptr);
std::shared_ptr<SafeController> MakeSafeController(
    RobotType robot_type,
    const std::string& path,
    std::shared_ptr<interface::RobotInterface> ri_ptr,
    std::shared_ptr<interface::UserCommandInterface> uc_ptr);
void StartSafeController(const std::shared_ptr<SafeController>& sc);
void StopSafeController(const std::shared_ptr<SafeController>& sc);

std::shared_ptr<StateBase> MakeStandUpState(
    RobotName robot_name, const std::string& name, std::shared_ptr<ControllerData> data_ptr);
std::shared_ptr<StateBase> MakeRLControlState(
    RobotName robot_name, const std::string& name, std::shared_ptr<ControllerData> data_ptr);
std::shared_ptr<StateBase> MakeLieDownState(
    RobotName robot_name, const std::string& name, std::shared_ptr<ControllerData> data_ptr);

QwStateMachine::QwStateMachine(RobotName robot_name, RemoteCommandType rct)
    : StateMachineBase(RobotType::QuadrupedWheel),
      robot_name_(robot_name),
      remote_cmd_type_(rct) {}

QwStateMachine::~QwStateMachine() = default;

void QwStateMachine::Start() {
    if (remote_cmd_type_ == RemoteCommandType::kKeyBoard) {
        uc_ptr_ = MakeKeyboardInterface(robot_name_);
    } else if (remote_cmd_type_ == RemoteCommandType::kGamepad) {
        auto gp_ptr = std::make_shared<GamepadInterface>(robot_name_);
        udp_server_ = MakeUdpServer(gp_ptr.get());
        uc_ptr_ = gp_ptr;
    } else if (remote_cmd_type_ == RemoteCommandType::kDDS) {
        auto dds_ptr = std::make_shared<DdsCommandInterface>(robot_name_);
        uc_ptr_ = dds_ptr;
    } else {
        std::cerr << "error user command interface! " << std::endl;
        exit(0);
    }
    uc_ptr_->SetMotionStateFeedback(&StateBase::msfb_);

    if (robot_name_ == RobotName::S10) {
        ri_ptr_ = std::make_shared<S10Interface>("S10");
        cp_ptr_ = std::make_shared<ControlParameters>(robot_name_);
    }

    if (remote_cmd_type_ == RemoteCommandType::kDDS) {
        auto dds_ptr = std::dynamic_pointer_cast<DdsCommandInterface>(uc_ptr_);
        if (dds_ptr) {
            dds_ptr->SetNode(ri_ptr_->get_node());
        }
    }

    std::shared_ptr<ControllerData> data_ptr = std::make_shared<ControllerData>();
    data_ptr->ri_ptr = ri_ptr_;
    data_ptr->uc_ptr = uc_ptr_;
    data_ptr->cp_ptr = cp_ptr_;

    sc_ptr_ = MakeSafeController(QuadrupedWheel, "", ri_ptr_, uc_ptr_);

    idle_controller_ = std::make_shared<IdleState>(robot_name_, "idle_state", data_ptr);
    standup_controller_ = MakeStandUpState(robot_name_, "standup_state", data_ptr);
    rl_controller_ = MakeRLControlState(robot_name_, "rl_control", data_ptr);
    joint_damping_controller_ = std::make_shared<JointDampingState>(robot_name_, "joint_damping", data_ptr);
    liedown_controller_ = MakeLieDownState(robot_name_, "liedown_state", data_ptr);

    current_controller_ = idle_controller_;
    current_state_name_ = kIdle;
    next_state_name_ = kIdle;

    ri_ptr_->Start();
    uc_ptr_->Start();
    StartSafeController(sc_ptr_);
    current_controller_->OnEnter();
}

std::shared_ptr<StateBase> QwStateMachine::GetStateControllerPtr(StateName state_name) {
    switch (state_name) {
        case StateName::kInvalid:
            return nullptr;
        case StateName::kIdle:
            return idle_controller_;
        case StateName::kStandUp:
            return standup_controller_;
        case StateName::kRLControl:
            return rl_controller_;
        case StateName::kJointDamping:
            return joint_damping_controller_;
        case StateName::kLieDown:
            return liedown_controller_;
        default:
            std::cerr << "error state name" << std::endl;
            return joint_damping_controller_;
    }
    return nullptr;
}

void QwStateMachine::Stop() {
    StopSafeController(sc_ptr_);
    uc_ptr_->Stop();
    ri_ptr_->Stop();
}

}  // namespace qw
