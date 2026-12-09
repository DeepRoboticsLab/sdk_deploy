/**
 * @file standup_state.hpp
 * @brief from sit state to stand state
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
class StandUpState : public StateBase{
private:
    VecXf init_joint_pos_, init_joint_vel_, current_joint_pos_, current_joint_vel_;
    double time_stamp_record_, run_time_;
    VecXf goal_joint_pos_, kp_, kd_;
    MatXf joint_cmd_;
    double stand_duration_ = 1.0;

    const float init_hipx_pos_;
    const float set_wheel_kd_ = 1.;

    void GetRobotJointValue();
    void RecordJointData();
    float GetHipYPosByHeight(float h);
    float GetKneePosByHeight(float h);

public:
    StandUpState(const RobotName& robot_name, const std::string& state_name,
        std::shared_ptr<ControllerData> data_ptr);
    ~StandUpState();
    virtual void OnEnter();
    virtual void OnExit();
    virtual void Run();
    virtual bool LoseControlJudge();
    virtual StateName GetNextStateName();
};

}  // namespace qw
