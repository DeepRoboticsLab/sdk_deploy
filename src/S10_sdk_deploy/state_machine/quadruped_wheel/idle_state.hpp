/**
 * @file idle_state.hpp
 * @brief robot need to confirm sensor input while in idle state
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once

#include "state_base.h"

namespace qw {
    class IdleState : public StateBase {
    private:
        int joint_normal_flag_ = -1;
        int imu_normal_flag_ = -1;
        bool first_enter_flag_ = true;
        VecXf joint_pos_, joint_vel_, joint_tau_;
        Vec3f rpy_, acc_, omg_;
        double enter_state_time_ = 10000.;
        double last_print_time = 0;

        void GetProprioceptiveData();
        int JointDataNormalCheck();
        int ImuDataNormalCheck();
        void DisplayProprioceptiveInfo();
        void DisplayAxisValue();
        void PrintEigenVectorf(const VecXf &vec, int width = 6);

    public:
        IdleState(const RobotName &robot_name, const std::string &state_name,
                  std::shared_ptr<ControllerData> data_ptr);
        ~IdleState();

        virtual void OnEnter() override;
        virtual void OnExit() override;
        virtual void Run() override;
        virtual bool LoseControlJudge() override;
        virtual StateName GetNextStateName() override;
    };
};
