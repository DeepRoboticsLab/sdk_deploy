#include "quadruped_wheel/qw_state_machine.hpp"

#include "quadruped_wheel/idle_state.hpp"
#include "quadruped_wheel/standup_state.hpp"
#include "quadruped_wheel/joint_damping_state.hpp"
#include "quadruped_wheel/rl_control_state.hpp"
#include "quadruped_wheel/liedown_state.hpp"
#include "keyboard_interface.hpp"
#include "gamepad_interface.hpp"
#include "hardware/s10_interface.hpp"
#include "udp_server.hpp"
#include "dds_command_interface.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>

#include "ros_node.hpp"

TimeTool::~TimeTool() {
    if (evptr != nullptr) {
        free(evptr);
        evptr = nullptr;
    }
    if (efd >= 0) {
        close(efd);
        efd = -1;
    }
    if (tfd >= 0) {
        close(tfd);
        tfd = -1;
    }
}

void TimeTool::time_init(int ms) {
    tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd == -1) {
        printf("create timer fd fail \r\n");
        return;
    }
    time_intv.it_value.tv_sec = 0;
    time_intv.it_value.tv_nsec = 1000 * 1000 * ms;
    time_intv.it_interval.tv_sec = time_intv.it_value.tv_sec;
    time_intv.it_interval.tv_nsec = time_intv.it_value.tv_nsec;

    printf("timer start ...\n");
    timerfd_settime(tfd, 0, &time_intv, NULL);

    efd = epoll_create1(0);
    if (efd == -1) {
        printf("create epoll fail \r\n");
        close(tfd);
        tfd = -1;
        return;
    }

    evptr = (struct epoll_event *) calloc(1, sizeof(struct epoll_event));
    if (evptr == NULL) {
        printf("epoll event calloc fail \r\n");
        close(tfd);
        close(efd);
        tfd = -1;
        efd = -1;
        return;
    }

    ev.data.fd = tfd;
    ev.events = EPOLLIN;
    epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev);
}

int TimeTool::time_interrupt() {
    if (efd < 0 || evptr == nullptr) {
        return 0;
    }
    fds = epoll_wait(efd, evptr, 1, 10);
    if (fds <= 0) {
        return 0;
    }
    if (evptr[0].events & EPOLLIN) {
        ret = read(evptr->data.fd, &value, sizeof(uint64_t));
        if (ret == -1) {
            printf("read return 1 -1, errno :%d \r\n", errno);
        }
        return 1;
    }
    return 0;
}

double TimeTool::getCurrentTime(double start_time) {
    clock_gettime(1, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9 - start_time;
}

double TimeTool::get_start_time() {
    clock_gettime(1, &system_time);
    return system_time.tv_sec + system_time.tv_nsec / 1e9;
}

void StateMachineBase::Run() {
    run_thread_.StartMember<StateMachineBase, &StateMachineBase::RunThread>(this);
    s10_ros::spin(ri_ptr_->get_node());
    run_thread_.Join();
}

void StateMachineBase::RunThread() {
    set_timer.time_init(5);
    startTime = set_timer.get_start_time();

    while (s10_ros::ok()) {
        if (set_timer.time_interrupt()) {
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
                std::printf("%s\n", current_controller_->state_name_.c_str());
                std::fflush(stdout);
                current_controller_->OnEnter();
                current_state_name_ = next_state_name_;
            }
            ++run_cnt_;
        }
    }
}

namespace qw {

QwStateMachine::QwStateMachine(RobotName robot_name, RemoteCommandType rct)
    : StateMachineBase(RobotType::QuadrupedWheel),
      robot_name_(robot_name),
      remote_cmd_type_(rct) {}

QwStateMachine::~QwStateMachine() {}

void QwStateMachine::Start() {
    if (remote_cmd_type_ == RemoteCommandType::kKeyBoard) {
        uc_ptr_ = std::make_shared<KeyboardInterface>(robot_name_);
    } else if (remote_cmd_type_ == RemoteCommandType::kGamepad) {
        auto gp_ptr = std::make_shared<GamepadInterface>(robot_name_);
        udp_server_ = std::make_shared<UdpServer>(gp_ptr.get());
        uc_ptr_ = gp_ptr;
    } else if (remote_cmd_type_ == RemoteCommandType::kDDS) {
        auto dds_ptr = std::make_shared<DdsCommandInterface>(robot_name_);
        uc_ptr_ = dds_ptr;
    } else {
        std::fprintf(stderr, "error user command interface! \n");
        exit(0);
    }
    uc_ptr_->SetMotionStateFeedback(&StateBase::msfb_);

    if (robot_name_ == RobotName::S10) {
        ri_ptr_ = std::make_shared<S10Interface>("S10");
        cp_ptr_ = std::make_shared<ControlParameters>(robot_name_);
    }

    // DDS 模式需要共享 ROS 2 节点
    if (remote_cmd_type_ == RemoteCommandType::kDDS) {
        auto dds_ptr = std::dynamic_pointer_cast<DdsCommandInterface>(uc_ptr_);
        if (dds_ptr) {
            dds_ptr->SetNode(ri_ptr_->get_node());
        }
    }

    std::shared_ptr<ControllerData> data_ptr = std::make_shared<ControllerData>();
    data_ptr->ri_ptr = ri_ptr_;
    data_ptr->uc_ptr = uc_ptr_;
    data_ptr->cp_ptr = cp_ptr_;

    sc_ptr_ = std::make_shared<SafeController>(QuadrupedWheel, "");
    sc_ptr_->SetRobotDataSource(ri_ptr_);
    sc_ptr_->SetUserCommandDataSource(uc_ptr_);

    idle_controller_ = std::make_shared<IdleState>(robot_name_, "idle_state", data_ptr);
    standup_controller_ = std::make_shared<StandUpState>(robot_name_, "standup_state", data_ptr);
    rl_controller_ = std::make_shared<RLControlState>(robot_name_, "rl_control", data_ptr);
    joint_damping_controller_ = std::make_shared<JointDampingState>(robot_name_, "joint_damping", data_ptr);
    liedown_controller_ = std::make_shared<LieDownState>(robot_name_, "liedown_state", data_ptr);

    current_controller_ = idle_controller_;
    current_state_name_ = kIdle;
    next_state_name_ = kIdle;

    ri_ptr_->Start();
    uc_ptr_->Start();
    sc_ptr_->Start();
    current_controller_->OnEnter();
}

std::shared_ptr<StateBase> QwStateMachine::GetStateControllerPtr(StateName state_name) {
    switch (state_name) {
        case StateName::kInvalid:
            return nullptr;
        case StateName::kIdle:
            return idle_controller_;
        case StateName::kStandUp:
            return standup_controller_;
        case StateName::kRLControl:
            return rl_controller_;
        case StateName::kJointDamping:
            return joint_damping_controller_;
        case StateName::kLieDown:
            return liedown_controller_;
        default:
            std::fprintf(stderr, "error state name\n");
            return joint_damping_controller_;
    }
}

void QwStateMachine::Stop() {
    if (sc_ptr_) sc_ptr_->Stop();
    if (udp_server_) udp_server_->Stop();
    if (uc_ptr_) uc_ptr_->Stop();
    if (ri_ptr_) ri_ptr_->Stop();
}

}  // namespace qw
