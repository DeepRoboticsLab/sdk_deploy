/**
 * @file joint_damping_state.hpp
 * @brief joint passive control state
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once

#include "state_base.h"
#include <memory>

namespace qw{
class JointDampingState : public StateBase{
private:
    double time_record_, run_time_;
    MatXf joint_cmd_;
public:
    JointDampingState(const RobotName& robot_name, const std::string& state_name,
        std::shared_ptr<ControllerData> data_ptr);
    ~JointDampingState();

    virtual void OnEnter();
    virtual void OnExit();
    virtual void Run();
    virtual bool LoseControlJudge();
    virtual StateName GetNextStateName();
};


};

