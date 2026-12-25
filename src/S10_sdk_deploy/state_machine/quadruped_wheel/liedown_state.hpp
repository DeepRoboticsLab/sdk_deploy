#pragma once

#include "state_base.h"

namespace qw {
class LieDownState : public StateBase {
private:
    VecXf init_joint_pos_, init_joint_vel_, current_joint_pos_, current_joint_vel_;
    double time_stamp_record_{0}, run_time_{0};
    VecXf goal_joint_pos_, kp_, kd_;
    MatXf joint_cmd_;
    double liedown_duration_;

    const float init_hipx_pos_ = Deg2Rad(0.f);
    const float set_wheel_kd_ = 1.f;

    void GetRobotJointValue();
    void RecordJointData();
    float GetHipYPosByHeight(float h);
    float GetKneePosByHeight(float h);

public:
    LieDownState(const RobotName& robot_name, const std::string& state_name,
                 std::shared_ptr<ControllerData> data_ptr);
    ~LieDownState() override;

    void OnEnter() override;
    void OnExit() override;
    void Run() override;
    bool LoseControlJudge() override;
    StateName GetNextStateName() override;
};
}  // namespace qw
