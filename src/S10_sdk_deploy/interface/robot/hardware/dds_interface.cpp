#include "hardware/s10_interface.hpp"
#include "hardware/dds_node_bridge.hpp"
#include "basic_function.hpp"
#include "state_machine_base.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <unistd.h>

namespace interface {

RobotInterface::RobotInterface(const std::string& robot_name, int dof_num)
    : robot_name_(robot_name), dof_num_(dof_num) {
    start_flag_ = true;
    joint_cmd_ = Eigen::Matrix<float, Eigen::Dynamic, 5>::Zero(dof_num_, 5);
    node_ = dds_bridge::CreateNode("rl_deploy");
}

RobotInterface::~RobotInterface() = default;

}  // namespace interface

struct DdsInterface::DdsHandles {
    std::unique_ptr<dds_bridge::RobotTransport> transport_;
};

bool DdsInterface::IsDataUpdatedFinished() {
    bool res = data_updated_[0];
    for (int i = 0; i < dof_num_; ++i) {
        res = res & data_updated_[i];
    }
    return res;
}

void DdsInterface::ResetPositionOffset() {
    std::memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));
    usleep(100 * 1000);
    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished() && dds_bridge::RuntimeOk()) {
        ++cnt;
        this->RefreshRobotData();
        dds_bridge::SpinSome(this->get_node());
        current_joint_pos = this->GetJointPosition();

        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i)) {
                data_updated_[i] = true;
            }
        }
        last_joint_pos = current_joint_pos;
        usleep(1000);
        if (cnt == 10000) {
            std::cout << data_updated_ << std::endl;
            std::cout << "joint data update is not finished\n";
        }
    }
    if (!dds_bridge::RuntimeOk()) {
        return;
    }
    for (int i = 1; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -210. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 90. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

DdsInterface::DdsInterface(const std::string &robot_name, const int &dof_num)
    : RobotInterface(robot_name, dof_num),
      handles_(std::make_unique<DdsHandles>()) {
    std::cout << robot_name << " is using Ecan Hardware Interface" << std::endl;
    joint_pos_ = VecXf::Zero(dof_num_);
    joint_vel_ = VecXf::Zero(dof_num_);
    joint_tau_ = VecXf::Zero(dof_num_);
    motor_temperture_ = VecXf::Zero(dof_num_);
    driver_temperture_ = VecXf::Zero(dof_num_);

    pos_offset_ = new float[dof_num_];
    joint_dir_ = new float[dof_num_];
    data_updated_ = new bool[dof_num_];
    joint_config_ = new JointConfig[dof_num_];
    control_word = new uint16_t[4];

    driver_status_.resize(dof_num_);
    joint_data_id_.resize(dof_num_);
    battery_data_.resize(BATTERY_DATA_SIZE);

    handles_->transport_ = std::make_unique<dds_bridge::RobotTransport>(
        node_,
        dof_num_,
        [this](const dds_bridge::JointStateSample& s) {
            ++run_cnt_;
            for (int i = 0; i < dof_num_; ++i) {
                joint_pos_(i) = s.position[i] * joint_dir_[i] + pos_offset_[i] / 180. * M_PI;
                joint_vel_(i) = s.velocity[i] * joint_dir_[i];
                joint_tau_(i) = s.torque[i] * joint_dir_[i];
                motor_temperture_(i) = float(s.motion_temp[i]);
                driver_temperture_(i) = float(s.driver_temp[i]);
                driver_status_[i] = s.status_word[i];
                joint_data_id_[i] = uint16_t(run_cnt_);
            }
            ri_ts_ = s.stamp_sec;
        },
        [this](const dds_bridge::ImuSample& s) {
            rpy_ << s.roll, s.pitch, s.yaw;
            acc_ << s.acc_x, s.acc_y, s.acc_z;
            omega_body_ << s.omega_x, s.omega_y, s.omega_z;
            imu_ts_ = s.stamp_sec;
        },
        [this](const dds_bridge::BatterySample& s) {
            battery_data_[0] = uint8_t(s.battery_level);
            remain_bat = battery_data_[0] / 100;
            battery_info_[0].battery_level = s.battery_level;
        });

    sleep(1);

    control_word[0] = kIndexDisable;
    control_word[1] = kIndexErrorReset;
    control_word[2] = kIndexEnable;
    control_word[3] = kIndexGetStatusWord;
    ResetJointError();
}

DdsInterface::~DdsInterface() {
    handles_.reset();
    delete[] pos_offset_;
    delete[] joint_dir_;
    delete[] data_updated_;
    delete[] joint_config_;
    delete[] control_word;
}

void DdsInterface::Start() {}
void DdsInterface::Stop() {}
double DdsInterface::GetInterfaceTimeStamp() { return ri_ts_; }
VecXf DdsInterface::GetJointPosition() { return joint_pos_; }
VecXf DdsInterface::GetJointVelocity() { return joint_vel_; }
VecXf DdsInterface::GetJointTorque() { return joint_tau_; }
Vec3f DdsInterface::GetImuRpy() { return rpy_; }
Vec3f DdsInterface::GetImuAcc() { return acc_; }
Vec3f DdsInterface::GetImuOmega() { return omega_body_; }
VecXf DdsInterface::GetContactForce() { return VecXf::Zero(4); }

void DdsInterface::ResetJointError() {
    dds_bridge::JointCmdSample cmd{};
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < dof_num_; ++i) {
            cmd.position[i] = 0;
            cmd.velocity[i] = 0;
            cmd.torque[i] = 0;
            cmd.kp[i] = 0;
            cmd.kd[i] = 0;
            cmd.control_word[i] = control_word[j];
        }
        std::cout << "ResetJointError publish!! \n" << std::endl;
        handles_->transport_->PublishJointsCmd(cmd, dof_num_);
        usleep(10 * 1000);
    }
}

void DdsInterface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    joint_cmd_ = input;
    dds_bridge::JointCmdSample cmd{};
    for (int i = 0; i < dof_num_; ++i) {
        cmd.position[i] = (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        cmd.velocity[i] = input(i, 3) * joint_dir_[i];
        cmd.torque[i] = input(i, 4) * joint_dir_[i];
        cmd.kp[i] = input(i, 0);
        cmd.kd[i] = input(i, 2);
        cmd.control_word[i] = kIndexMotorControl;
    }
    std::cout << "SetJointCommand publish!! \n" << std::endl;
    handles_->transport_->PublishJointsCmd(cmd, dof_num_);
}

VecXf DdsInterface::GetMotorTemperture() { return motor_temperture_; }
VecXf DdsInterface::GetDriverTemperture() { return driver_temperture_; }
double DdsInterface::GetImuTimestamp() { return imu_ts_; }
std::vector<uint16_t> DdsInterface::GetBatteryData() { return battery_data_; }
std::vector<uint16_t> DdsInterface::GetDriverStatusWord() { return driver_status_; }
std::vector<uint16_t> DdsInterface::GetJointDataID() { return joint_data_id_; }
void DdsInterface::RefreshRobotData() {}

void S10Interface::ResetPositionOffset() {
    std::memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));

    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished() && dds_bridge::RuntimeOk()) {
        ++cnt;
        usleep(1000);

        dds_bridge::SpinSome(this->get_node());
        current_joint_pos = this->GetJointPosition();
        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i) &&
                !std::isnan(current_joint_pos(i))) {
                data_updated_[i] = true;
                std::cout << "joint " << i << " data updated at " << cnt << " cnt!" << std::endl;
            }
        }
        last_joint_pos = current_joint_pos;

        if (cnt > 10000) {
            for (int i = 0; i < dof_num_; ++i) {
                std::cout << i << " :" << data_updated_[i] << std::endl;
            }
            std::cout << "joint data update is not finished\n";
        }
    }
    if (!dds_bridge::RuntimeOk()) {
        return;
    }
    for (int i = 1; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -140. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 140. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 2; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

S10Interface::S10Interface(const std::string &robot_name) : DdsInterface(robot_name, 16) {
    battery_data_.resize(2 * BATTERY_DATA_SIZE);

    float init_pos_offset[16] =
                        {-35, -145, 156, 0.,
                         35, -145, 156, 0,
                         -35, 145, -156, 0,
                         35, 145, -156, 0};
    float joint_dir[16] = {1, 1, -1, 1,
                           1, -1, 1, -1,
                           -1, 1, -1, 1.,
                           -1, -1, 1, -1};
    for (int i = 0; i < dof_num_; ++i) {
        pos_offset_[i] = init_pos_offset[i];
        joint_dir_[i] = joint_dir[i];
        data_updated_[i] = false;
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

S10Interface::~S10Interface() = default;

void S10Interface::Start() {
    time_stamp_ = GetTimestampMs();
    ResetPositionOffset();
}

void S10Interface::Stop() {}

void S10Interface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    dds_bridge::JointCmdSample cmd{};
    for (int i = 0; i < dof_num_; ++i) {
        cmd.position[i] = (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        cmd.velocity[i] = input(i, 3) * joint_dir_[i];
        cmd.torque[i] = input(i, 4) * joint_dir_[i];
        cmd.kp[i] = input(i, 0);
        if (i % 4 == 3) {
            cmd.kp[i] = 0;
        }
        cmd.kd[i] = input(i, 2);
        cmd.control_word[i] = kIndexMotorControl;
    }
    handles_->transport_->PublishJointsCmd(cmd, dof_num_);
}

void TimeTool::time_init(int ms) {
    tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd == -1) {
        printf("create timer fd fail \r\n");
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
    }

    evptr = (struct epoll_event *) calloc(1, sizeof(struct epoll_event));
    if (evptr == NULL) {
        printf("epoll event calloc fail \r\n");
        close(tfd);
        close(efd);
    }

    ev.data.fd = tfd;
    ev.events = EPOLLIN;
    epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev);
}

int TimeTool::time_interrupt() {
    fds = epoll_wait(efd, evptr, 1, 10);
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
    run_thread_ = std::thread(&StateMachineBase::RunThread, this);
    dds_bridge::Spin(ri_ptr_->get_node());

    if (run_thread_.joinable())
        run_thread_.join();
}

void StateMachineBase::RunThread() {
    set_timer.time_init(5);
    startTime = set_timer.get_start_time();

    while (dds_bridge::RuntimeOk()) {
        if (set_timer.time_interrupt()) {
            ri_ptr_->RefreshRobotData();

            current_controller_->Run();

            if (current_controller_->LoseControlJudge()){
                next_state_name_ = StateName::kJointDamping;
            }
            else {
                next_state_name_ = current_controller_->GetNextStateName();
            }

            if (next_state_name_ != current_state_name_) {
                current_controller_->OnExit();
                std::cout << current_controller_->state_name_ << " ------------> ";
                current_controller_ = GetStateControllerPtr(next_state_name_);
                std::cout << current_controller_->state_name_ << std::endl;
                current_controller_->OnEnter();
                current_state_name_ = next_state_name_;
            }
            ++run_cnt_;
        }
    }
}
