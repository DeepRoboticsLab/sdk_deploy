#include "context.hpp"
#include "state_machine_base.h"

void StateMachineBase::Run() {
    run_thread_ = std::thread(&StateMachineBase::RunThread, this);
    s10::ros::Spin(ri_ptr_->get_node());

    if (run_thread_.joinable())
        run_thread_.join();
}

bool StateMachineBase::MiddlewareRunning() {
    return s10::ros::Ok();
}

uint8_t interface::UserCommandInterface::CurrentMotionState() const {
    return msfb_->GetCurrentState();
}
