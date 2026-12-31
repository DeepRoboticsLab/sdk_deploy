/**
 * @file user_command_interface.h
 * @brief this file is used for robot's user command input
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */
#pragma once

#include "command_types.h"
#include "command_types.h"

class MotionStateFeedback;

namespace interface {

uint8_t GetMotionFeedbackCurrentState(MotionStateFeedback* msfb);

class UserCommandInterface {
public:
    UserCommandInterface(types::RobotName robot_name) {
        robot_name_ = robot_name;
        usr_cmd_ = new types::UserCommand();
        std::memset(usr_cmd_, 0, sizeof(types::UserCommand));
    }
    virtual ~UserCommandInterface() {
        delete usr_cmd_;
    }

    virtual void Start() = 0;
    virtual void Stop() = 0;
    virtual types::UserCommand* GetUserCommand() = 0;

    virtual void SetMotionStateFeedback(MotionStateFeedback* msfb) {
        msfb_ = msfb;
    }

    MotionStateFeedback* msfb_{nullptr};
    types::RobotName robot_name_;
    types::UserCommand* usr_cmd_;
};

}  // namespace interface
