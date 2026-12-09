#pragma once

#include "state_base.h"
#include <memory>

namespace qw {
class IdleState : public StateBase {
public:
    IdleState(const RobotName& robot_name, const std::string& state_name,
              std::shared_ptr<ControllerData> data_ptr);
    ~IdleState() override {}

    void OnEnter() override;
    void OnExit() override;
    void Run() override;
    bool LoseControlJudge() override;
    StateName GetNextStateName() override;

private:
    void GetProprioceptiveData();
    int JointDataNormalCheck();
    int ImuDataNormalCheck();
    void DisplayProprioceptiveInfo();
    void DisplayAxisValue();
    void PrintEigenVectorf(const VecXf& vec, int width = 6);

    int joint_normal_flag_ = -1;
    int imu_normal_flag_ = -1;
    bool first_enter_flag_ = true;
    VecXf joint_pos_;
    VecXf joint_vel_;
    VecXf joint_tau_;
    Vec3f rpy_;
    Vec3f acc_;
    Vec3f omg_;
    double enter_state_time_ = 10000.0;
    double last_print_time_ = 0.0;
};
}
