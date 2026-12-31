/**
 * @file quadruped_state_machine.hpp
 * @brief for robot to switch control state by user command input
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once

#include "state_base.h"
#include "state_machine_base.h"
#include "quadruped_wheel/rl_control_state.hpp"
#include "posture_states.h"
#include "command_sources.h"

namespace qw{
class QwStateMachine : public StateMachineBase{
private:

    std::unique_ptr<PostureStates> posture_;
    std::shared_ptr<StateBase> rl_controller_;
    std::shared_ptr<UdpServer> udp_server_;

public:
    const RobotName robot_name_;
    const RemoteCommandType remote_cmd_type_;

    QwStateMachine(RobotName robot_name, RemoteCommandType rct):StateMachineBase(RobotType::QuadrupedWheel),
    robot_name_(robot_name),
    remote_cmd_type_(rct) {}
    ~QwStateMachine(){}

    void Start(){
        ri_ptr_ = MakeS10Interface();
        cp_ptr_ = std::make_shared<ControlParameters>(robot_name_);
        switch (remote_cmd_type_) {
            case RemoteCommandType::kKeyBoard:
                uc_ptr_ = MakeKeyboard(robot_name_);
                break;
            case RemoteCommandType::kGamepad:
                uc_ptr_ = MakeGamepad(robot_name_, &StateBase::msfb_, udp_server_);
                break;
            case RemoteCommandType::kDDS:
                uc_ptr_ = MakeDdsCommand(robot_name_, ri_ptr_->get_node());
                break;
            default:
                throw std::invalid_argument("Unknown command interface");
        }
        uc_ptr_->SetMotionStateFeedback(&StateBase::msfb_);

        std::shared_ptr<ControllerData> data_ptr = std::make_shared<ControllerData>();
        data_ptr->ri_ptr = ri_ptr_;
        data_ptr->uc_ptr = uc_ptr_;
        data_ptr->cp_ptr = cp_ptr_;

        sc_ptr_ = std::make_shared<SafeController>(QuadrupedWheel, "");
        sc_ptr_->SetRobotDataSource(ri_ptr_);
        sc_ptr_->SetUserCommandDataSource(uc_ptr_);

        posture_ = std::make_unique<PostureStates>(robot_name_, data_ptr);
        rl_controller_ = std::make_shared<RLControlState>(robot_name_, "rl_control", data_ptr);

        current_controller_ = posture_->idle;
        current_state_name_ = kIdle;
        next_state_name_ = kIdle;

        ri_ptr_->Start();
        if (!s10::Ok()) return;
        uc_ptr_->Start();
        sc_ptr_->Start();
        current_controller_->OnEnter();
    }


    std::shared_ptr<StateBase> GetStateControllerPtr(StateName state_name){
        switch(state_name){
            case StateName::kInvalid:{
                return nullptr;
            }
            case StateName::kIdle:{
                return posture_->idle;
            }
            case StateName::kStandUp:{
                return posture_->standup;
            }
            case StateName::kRLControl:{
                return rl_controller_;
            }
            case StateName::kJointDamping:{
                return posture_->joint_damping;
            }
            case StateName::kLieDown:
            {
                return posture_->liedown;
            }
            default:{
                std::cerr << "error state name" << std::endl;
                return posture_->joint_damping;
            }
        }
        return nullptr;
    }

    void Stop(){
        sc_ptr_->Stop();
        uc_ptr_->Stop();
        ri_ptr_->Stop();
    }

};
};
