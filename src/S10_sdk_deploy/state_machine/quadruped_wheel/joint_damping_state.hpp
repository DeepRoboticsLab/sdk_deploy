#pragma once

#include "state_base.h"

namespace qw {
class JointDampingState : public StateBase {
private:
    double time_record_{0}, run_time_{0};
    MatXf joint_cmd_;

public:
    JointDampingState(const RobotName& robot_name, const std::string& state_name,
                      std::shared_ptr<ControllerData> data_ptr);
    ~JointDampingState() override;

    void OnEnter() override;
    void OnExit() override;
    void Run() override;
    bool LoseControlJudge() override;
    StateName GetNextStateName() override;
};
}  // namespace qw
