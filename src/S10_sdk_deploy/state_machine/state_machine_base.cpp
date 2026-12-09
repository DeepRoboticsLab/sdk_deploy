#include "state_machine_base.h"

#include "rcl_node_wrapper.hpp"
#include "robot_interface.h"
#include "safe_controller.hpp"

#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

void TimeTool::time_init(int ms) {
    tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd == -1) {
        printf("create timer fd fail\r\n");
        return;
    }
    time_intv.it_value.tv_sec = 0;
    time_intv.it_value.tv_nsec = 1000 * 1000 * ms;
    time_intv.it_interval = time_intv.it_value;
    timerfd_settime(tfd, 0, &time_intv, nullptr);
    printf("timer start ...\n");

    efd = epoll_create1(0);
    if (efd == -1) {
        close(tfd);
        tfd = -1;
        return;
    }
    evptr = static_cast<struct epoll_event*>(calloc(1, sizeof(struct epoll_event)));
    if (evptr == nullptr) {
        close(efd);
        close(tfd);
        efd = -1;
        tfd = -1;
        return;
    }
    ev.data.fd = tfd;
    ev.events = EPOLLIN;
    epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev);
}

int TimeTool::time_interrupt() {
    if (efd < 0 || evptr == nullptr) return 0;
    fds = epoll_wait(efd, evptr, 1, 10);
    if (evptr[0].events & EPOLLIN) {
        ret = read(evptr[0].data.fd, &value, sizeof(value));
        if (ret == -1) {
            const int error = errno;
            std::fflush(stdout);
            std::fprintf(stderr, "read timer fd error: %d\n", error);
            std::fflush(stderr);
            return 0;
        }
        return 1;
    }
    return 0;
}

double TimeTool::getCurrentTime(double start_time) {
    clock_gettime(CLOCK_MONOTONIC, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9 - start_time;
}

double TimeTool::get_start_time() {
    clock_gettime(CLOCK_MONOTONIC, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9;
}

void StateMachineBase::Run() {
    run_thread_ = std::thread(&StateMachineBase::RunThread, this);
    RclNode::GetInstance()->Spin();
    if (run_thread_.joinable()) run_thread_.join();
}

void StateMachineBase::RunThread() {
    set_timer.time_init(5);
    startTime = set_timer.get_start_time();

    while (RclNodeWrapper::Ok()) {
        if (!set_timer.time_interrupt()) continue;
        ri_ptr_->RefreshRobotData();
        current_controller_->Run();

        if (current_controller_->LoseControlJudge()) {
            next_state_name_ = StateName::kJointDamping;
        } else {
            next_state_name_ = current_controller_->GetNextStateName();
        }

        if (next_state_name_ != current_state_name_) {
            current_controller_->OnExit();
            std::printf("%s ------------> ", current_controller_->state_name_.c_str());
            current_controller_ = GetStateControllerPtr(next_state_name_);
            std::puts(current_controller_->state_name_.c_str());
            std::fflush(stdout);
            current_controller_->OnEnter();
            current_state_name_ = next_state_name_;
        }
        ++run_cnt_;
    }
}
