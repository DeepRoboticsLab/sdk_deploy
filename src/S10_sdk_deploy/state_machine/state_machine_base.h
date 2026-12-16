/**
 * @file state_machine_base.h
 * @brief state machine base class for different robot state machine control
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */

#pragma once

#include "state_base.h"
#include "safe_controller.hpp"
#include "posix_sync.hpp"
#include <ctime>
#include <sys/epoll.h>
#include <sys/timerfd.h>

class TimeTool {
private:
    int tfd = -1;    /**< Timer descriptor.*/
    int efd = -1;    /**< Epoll descriptor.*/
    int fds = 0, ret = 0; /**< Variables used to initialize the timer.*/
    uint64_t value = 0; /**< Variables used to initialize the timer.*/
    struct epoll_event ev{}, *evptr = nullptr; /**< Variables used to initialize the timer.*/
    struct itimerspec time_intv{};  /**< Variables used to initialize the timer.*/
public:
    timespec system_time{}; /**< A class for accurately obtaining time.*/

    ~TimeTool();
    void time_init(int ms);
    int time_interrupt();
    double getCurrentTime(double start_time);
    double get_start_time();
};


class StateMachineBase {
private:
    /* data */
public:
    StateMachineBase(const RobotType &robot_type) : robot_type_(robot_type) {}

    virtual ~StateMachineBase() {}

    virtual void Start() = 0;

    virtual void Run();

    virtual void RunThread();

    virtual void Stop() = 0;

    virtual std::shared_ptr<StateBase> GetStateControllerPtr(StateName state_name) = 0;

    const RobotType robot_type_;

    int run_cnt_ = 0;
    double _dt = 0.001, startTime;
    TimeTool set_timer{};

    std::shared_ptr<UserCommandInterface> uc_ptr_;
    std::shared_ptr<RobotInterface> ri_ptr_;
    std::shared_ptr<ControlParameters> cp_ptr_;
    std::shared_ptr<SafeController> sc_ptr_;

    std::shared_ptr<StateBase> current_controller_;
    StateName current_state_name_, next_state_name_;

    s10_sync::PosixThread run_thread_;
};
