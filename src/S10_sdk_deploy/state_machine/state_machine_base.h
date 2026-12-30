#pragma once

#include "custom_types.h"
#include <ctime>
#include <memory>
#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <thread>

using namespace types;

namespace interface {
class UserCommandInterface;
class RobotInterface;
}  // namespace interface
class ControlParameters;
class SafeController;
class StateBase;

class TimeTool {
private:
    int tfd{-1};
    int efd{-1};
    int fds{0}, ret{0};
    uint64_t value{0};
    struct epoll_event ev{};
    struct epoll_event* evptr{nullptr};
    struct itimerspec time_intv{};

public:
    timespec system_time{};

    void time_init(int ms);
    int time_interrupt();
    double getCurrentTime(double start_time);
    double get_start_time();
};

class StateMachineBase {
public:
    explicit StateMachineBase(const RobotType& robot_type) : robot_type_(robot_type) {}
    virtual ~StateMachineBase();

    virtual void Start() = 0;
    virtual void Run();
    virtual void RunThread();
    virtual void Stop() = 0;
    virtual std::shared_ptr<StateBase> GetStateControllerPtr(StateName state_name) = 0;

    const RobotType robot_type_;

    int run_cnt_ = 0;
    double _dt = 0.001, startTime = 0.0;
    TimeTool set_timer{};

    std::shared_ptr<interface::UserCommandInterface> uc_ptr_;
    std::shared_ptr<interface::RobotInterface> ri_ptr_;
    std::shared_ptr<ControlParameters> cp_ptr_;
    std::shared_ptr<SafeController> sc_ptr_;

    std::shared_ptr<StateBase> current_controller_;
    StateName current_state_name_{kInvalid}, next_state_name_{kInvalid};

    std::thread run_thread_;
};
