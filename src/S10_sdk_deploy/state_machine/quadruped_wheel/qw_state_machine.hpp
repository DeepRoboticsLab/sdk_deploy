/**
 * @file quadruped_state_machine.hpp
 * @brief for robot to switch control state by user command input
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once

#include "state_base.h"
#include "state_machine_base.h"
#include <memory>

class UdpServer;

namespace qw{
class QwStateMachine : public StateMachineBase{
private:

    std::shared_ptr<StateBase> idle_controller_;
    std::shared_ptr<StateBase> standup_controller_;
    std::shared_ptr<StateBase> rl_controller_;
    std::shared_ptr<StateBase> joint_damping_controller_;
    std::shared_ptr<StateBase> car_move_controller_;
    std::shared_ptr<StateBase> liedown_controller_;

    std::shared_ptr<UdpServer> udp_server_;

public:
    const RobotName robot_name_;
    const RemoteCommandType remote_cmd_type_;

    QwStateMachine(RobotName robot_name, RemoteCommandType rct);
    ~QwStateMachine() override;

    void Start() override;
    std::shared_ptr<StateBase> GetStateControllerPtr(StateName state_name) override;
    void Stop() override;
};
};
