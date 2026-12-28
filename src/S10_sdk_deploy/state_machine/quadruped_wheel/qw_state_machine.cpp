#include "qw_state_machine.hpp"
#include "qw_state_factory.hpp"

namespace qw {
void QwStateMachine::Start(){
        if(remote_cmd_type_ == RemoteCommandType::kKeyBoard){
            uc_ptr_ = detail::make_keyboard(robot_name_);
        }else if(remote_cmd_type_ == RemoteCommandType::kGamepad){
            uc_ptr_ = detail::make_gamepad(robot_name_, udp_server_);
        }else if(remote_cmd_type_ == RemoteCommandType::kDDS){
            auto dds_ptr = detail::make_dds(robot_name_);
            uc_ptr_ = dds_ptr;
        }else{
            std::cerr << "error user command interface! " << std::endl;
            exit(0);
        }
        uc_ptr_->SetMotionStateFeedback(&StateBase::msfb_);

        if(robot_name_ == RobotName::S10){

            ri_ptr_ = detail::make_s10_interface("S10");

            cp_ptr_ = std::make_shared<ControlParameters>(robot_name_);
        }

        // DDS 模式需要共享 ROS 2 节点
        if(remote_cmd_type_ == RemoteCommandType::kDDS){
            detail::share_node(uc_ptr_, ri_ptr_);
        }

        std::shared_ptr<ControllerData> data_ptr = std::make_shared<ControllerData>();
        data_ptr->ri_ptr = ri_ptr_;
        data_ptr->uc_ptr = uc_ptr_;
        data_ptr->cp_ptr = cp_ptr_;

        sc_ptr_ = std::make_shared<SafeController>(QuadrupedWheel, "");
        sc_ptr_->SetRobotDataSource(ri_ptr_);
        sc_ptr_->SetUserCommandDataSource(uc_ptr_);

        idle_controller_ = detail::make_idle(robot_name_, "idle_state", data_ptr);
        standup_controller_ = detail::make_standup(robot_name_, "standup_state", data_ptr);
        rl_controller_ = detail::make_rl(robot_name_, "rl_control", data_ptr);
        joint_damping_controller_ = detail::make_damping(robot_name_, "joint_damping", data_ptr);
        liedown_controller_ = detail::make_liedown(robot_name_, "liedown_state", data_ptr);

        current_controller_ = idle_controller_;
        current_state_name_ = kIdle;
        next_state_name_ = kIdle;

        ri_ptr_->Start();
        uc_ptr_->Start();
        sc_ptr_->Start();
        current_controller_->OnEnter();
    }
}  // namespace qw
