#include "qw_state_machine.hpp"
#include "idle_state.hpp"
#include "standup_state.hpp"
#include "joint_damping_state.hpp"
#include "rl_control_state.hpp"
#include "liedown_state.hpp"
#include "keyboard_interface.hpp"
#include "gamepad_interface.hpp"
#include "udp_server.hpp"
#include "dds_command_interface.hpp"
#include "hardware/s10_interface.hpp"
#include "safe_controller.hpp"
#include "control_parameters.h"

#include <cstdio>
#include <cstdlib>

namespace qw {
QwStateMachine::QwStateMachine(RobotName robot_name, RemoteCommandType rct)
    : StateMachineBase(RobotType::QuadrupedWheel),
      robot_name_(robot_name), remote_cmd_type_(rct) {}

QwStateMachine::~QwStateMachine() = default;

void QwStateMachine::Start() {
    if (remote_cmd_type_ == RemoteCommandType::kKeyBoard) {
        uc_ptr_ = std::make_shared<KeyboardInterface>(robot_name_);
    } else if (remote_cmd_type_ == RemoteCommandType::kGamepad) {
        auto gp_ptr = std::make_shared<GamepadInterface>(robot_name_);
        udp_server_ = std::make_shared<UdpServer>(gp_ptr.get());
        uc_ptr_ = gp_ptr;
    } else if (remote_cmd_type_ == RemoteCommandType::kDDS) {
        uc_ptr_ = std::make_shared<DdsCommandInterface>(robot_name_);
    } else {
        std::fflush(stdout);
        std::fprintf(stderr, "error user command interface!\n");
        std::fflush(stderr);
        std::exit(EXIT_FAILURE);
    }
    uc_ptr_->SetMotionStateFeedback(&StateBase::msfb_);

    if (robot_name_ == RobotName::S10) {
        ri_ptr_ = std::make_shared<S10Interface>("S10");
        cp_ptr_ = std::make_shared<ControlParameters>(robot_name_);
    }
    if (!ri_ptr_ || !cp_ptr_) {
        std::fflush(stdout);
        std::fprintf(stderr, "unsupported robot\n");
        std::fflush(stderr);
        std::exit(EXIT_FAILURE);
    }

    if (remote_cmd_type_ == RemoteCommandType::kDDS) {
        auto dds_ptr = std::dynamic_pointer_cast<DdsCommandInterface>(uc_ptr_);
        if (dds_ptr) dds_ptr->SetNode(ri_ptr_->get_node());
    }

    auto data_ptr = std::make_shared<ControllerData>();
    data_ptr->ri_ptr = ri_ptr_;
    data_ptr->uc_ptr = uc_ptr_;
    data_ptr->cp_ptr = cp_ptr_;

    sc_ptr_ = std::make_shared<SafeController>(QuadrupedWheel, "");
    sc_ptr_->SetRobotDataSource(ri_ptr_);
    sc_ptr_->SetUserCommandDataSource(uc_ptr_);

    idle_controller_ = std::make_shared<IdleState>(robot_name_, "idle_state", data_ptr);
    standup_controller_ = std::make_shared<StandUpState>(robot_name_, "standup_state", data_ptr);
    rl_controller_ = std::make_shared<RLControlState>(robot_name_, "rl_control", data_ptr);
    joint_damping_controller_ = std::make_shared<JointDampingState>(robot_name_, "joint_damping", data_ptr);
    liedown_controller_ = std::make_shared<LieDownState>(robot_name_, "liedown_state", data_ptr);

    current_controller_ = idle_controller_;
    current_state_name_ = kIdle;
    next_state_name_ = kIdle;

    ri_ptr_->Start();
    uc_ptr_->Start();
    sc_ptr_->Start();
    current_controller_->OnEnter();
}

std::shared_ptr<StateBase> QwStateMachine::GetStateControllerPtr(StateName state_name) {
    switch (state_name) {
        case StateName::kInvalid: return nullptr;
        case StateName::kIdle: return idle_controller_;
        case StateName::kStandUp: return standup_controller_;
        case StateName::kRLControl: return rl_controller_;
        case StateName::kJointDamping: return joint_damping_controller_;
        case StateName::kLieDown: return liedown_controller_;
        default:
            std::fflush(stdout);
            std::fprintf(stderr, "error state name\n");
            std::fflush(stderr);
            return joint_damping_controller_;
    }
}

void QwStateMachine::Stop() {
    sc_ptr_->Stop();
    uc_ptr_->Stop();
    ri_ptr_->Stop();
}
}
