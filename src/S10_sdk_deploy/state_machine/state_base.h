#pragma once

#include "common_types.h"
#include "custom_types.h"
#include "robot_interface.h"
#include "user_command_interface.h"
#include "motion_state_feedback.hpp"
#include "basic_function.hpp"
#include "parameters/control_parameters.h"
#include <cstring>
#include <memory>
#include <string>

using namespace types;
using namespace interface;

struct ControllerData {
    std::shared_ptr<RobotInterface> ri_ptr;
    std::shared_ptr<UserCommandInterface> uc_ptr;
    std::shared_ptr<ControlParameters> cp_ptr;
};

class StateBase {
public:
    StateBase(const RobotName& robot_name, const std::string& state_name,
              std::shared_ptr<ControllerData> data_ptr)
        : state_name_(state_name),
          robot_name_(robot_name),
          data_ptr_(std::move(data_ptr)) {
        ri_ptr_ = data_ptr_->ri_ptr;
        uc_ptr_ = data_ptr_->uc_ptr;
        cp_ptr_ = data_ptr_->cp_ptr;
        std::memset(&msfb_, 0, sizeof(msfb_));
    }

    virtual ~StateBase() = default;

    virtual void OnEnter() = 0;
    virtual void OnExit() = 0;
    virtual void Run() = 0;
    virtual bool LoseControlJudge() = 0;
    virtual StateName GetNextStateName() = 0;

    std::string state_name_;
    RobotName robot_name_;

    std::shared_ptr<ControllerData> data_ptr_;
    std::shared_ptr<RobotInterface> ri_ptr_;
    std::shared_ptr<UserCommandInterface> uc_ptr_;
    std::shared_ptr<ControlParameters> cp_ptr_;

    static MotionStateFeedback msfb_;
};
