/**
 * @file state_base.h
 * @brief base class for robot state control
 */
#pragma once

#include "common_types.h"
#include "custom_types.h"
#include "motion_state_feedback.hpp"
#include <memory>
using namespace types;

namespace interface {
class RobotInterface;
class UserCommandInterface;
}

class ControlParameters;

struct ControllerData {
    std::shared_ptr<interface::RobotInterface> ri_ptr;
    std::shared_ptr<interface::UserCommandInterface> uc_ptr;
    std::shared_ptr<ControlParameters> cp_ptr;
};

class StateBase {
public:
    StateBase(const RobotName& robot_name, const std::string& state_name,
              std::shared_ptr<ControllerData> data_ptr)
        : robot_name_(robot_name), state_name_(state_name), data_ptr_(data_ptr) {
        ri_ptr_ = data_ptr_->ri_ptr;
        uc_ptr_ = data_ptr_->uc_ptr;
        cp_ptr_ = data_ptr_->cp_ptr;
        msfb_.Clear();
    }
    virtual ~StateBase() {}

    virtual void OnEnter() = 0;
    virtual void OnExit() = 0;
    virtual void Run() = 0;
    virtual bool LoseControlJudge() = 0;
    virtual StateName GetNextStateName() = 0;

    std::string state_name_;
    RobotName robot_name_;
    std::shared_ptr<ControllerData> data_ptr_;
    std::shared_ptr<interface::RobotInterface> ri_ptr_;
    std::shared_ptr<interface::UserCommandInterface> uc_ptr_;
    std::shared_ptr<ControlParameters> cp_ptr_;

    static MotionStateFeedback msfb_;
};
