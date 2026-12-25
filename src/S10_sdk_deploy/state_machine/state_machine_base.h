#pragma once

#include "state_base.h"
#include "safe_controller.hpp"

class TimeTool {
private:
    int tfd, efd, fds, ret;
    uint64_t value;
    struct epoll_event ev, *evptr;
    struct itimerspec time_intv;
public:
    timespec system_time;
    void time_init(int ms);
    int time_interrupt();
    double getCurrentTime(double start_time);
    double get_start_time();
};

class StateMachineBase {
public:
    explicit StateMachineBase(const RobotType &robot_type) : robot_type_(robot_type) {}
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
    std::thread run_thread_;
};
