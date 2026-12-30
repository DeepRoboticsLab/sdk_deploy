#include "safe_controller.hpp"
#include "basic_function.hpp"
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <unistd.h>

SafeController::SafeController(RobotType robot_type, const std::string& /*path*/)
    : robot_type_(robot_type) {
    robot_error_state_.error_code = 0;
    last_error_code_ = 0;
    error_driver_map_.clear();
}

SafeController::~SafeController() = default;

void SafeController::SetRobotDataSource(std::shared_ptr<interface::RobotInterface> ri) {
    ri_ptr_ = std::move(ri);
    joint_data_same_cnt_.resize(ri_ptr_->dof_num_, 0);
}

void SafeController::SetUserCommandDataSource(std::shared_ptr<interface::UserCommandInterface> uc) {
    uc_ptr_ = std::move(uc);
    usr_cmd_ = uc_ptr_->GetUserCommand();
}

void SafeController::Start() {
    start_thread_flag_ = true;
    judge_thread_ = std::thread(std::bind(&SafeController::Run, this));
}

bool SafeController::IsImuDataNormal() {
    double current_imu_ts_ = ri_ptr_->GetImuTimestamp();
    Vec3f rpy = ri_ptr_->GetImuRpy();
    Vec3f acc = ri_ptr_->GetImuAcc();
    Vec3f omg = ri_ptr_->GetImuOmega();
    if (imu_check_flag_) {
        last_imu_ts_ = current_imu_ts_;
        imu_check_time_ = current_time_;
        imu_check_flag_ = false;
    }

    bool res = true;
    robot_error_state_.imu_update_overtime = 0;
    if (current_imu_ts_ != last_imu_ts_) {
        last_imu_ts_ = current_imu_ts_;
        imu_check_time_ = current_time_;
    }
    if (current_time_ - imu_check_time_ == 0.2) {
        std::cout << "========== imu lag warning ========>> "
                  << current_time_ - imu_check_time_ << std::endl;
    }

    for (int i = 0; i < 3; ++i) {
        if (std::isnan(rpy(i)) || std::isnan(acc(i)) || std::isnan(omg(i))) {
            res = false;
            robot_error_state_.imu_num_error = 1;
        }
    }
    return res;
}

bool SafeController::IsJointDataNormal() {
    double ri_ts_ = ri_ptr_->GetInterfaceTimeStamp();
    VecXf joint_pos = ri_ptr_->GetJointPosition();
    VecXf joint_vel = ri_ptr_->GetJointVelocity();
    VecXf joint_tau = ri_ptr_->GetJointTorque();
    std::vector<uint16_t> joint_id = ri_ptr_->GetJointDataID();
    (void)joint_id;
    if (joint_check_flag_) {
        joint_check_flag_ = false;
        last_ri_ts_ = ri_ts_;
        last_joint_pos_ = joint_pos;
        last_joint_vel_ = joint_vel;
        last_joint_tau_ = joint_tau;
    }
    bool res = true;
    robot_error_state_.joint_update_error = 0;
    if (last_ri_ts_ != ri_ts_) {
        last_ri_ts_ = ri_ts_;
        ri_check_time_ = current_time_;
    }

    robot_error_state_.joint_num_error = 0;
    joint_update_state_ = 0;
    for (int i = 0; i < joint_pos.size(); ++i) {
        if (std::isnan(joint_pos(i)) || std::isnan(joint_vel(i)) || std::isnan(joint_tau(i))) {
            robot_error_state_.joint_num_error = 1;
            res = false;
        }
        if (joint_pos(i) == last_joint_pos_(i) &&
            joint_vel(i) == last_joint_vel_(i) &&
            joint_tau(i) == last_joint_tau_(i)) {
            joint_data_same_cnt_[i]++;
        } else {
            joint_data_same_cnt_[i] = 0;
        }
    }
    last_joint_pos_ = joint_pos;
    last_joint_vel_ = joint_vel;
    last_joint_tau_ = joint_tau;
    if (run_cnt_ % 5000 == 0) {
        std::cout << "joint_pos: " << joint_pos.transpose() << std::endl;
        std::cout << "joint_vel: " << joint_vel.transpose() << std::endl;
    }
    return res;
}

bool SafeController::IsDriverStatusNormal() {
    std::vector<uint16_t> status_word = ri_ptr_->GetDriverStatusWord();
    bool res = true;
    robot_error_state_.driver_error = 0;
    for (size_t i = 0; i < status_word.size(); ++i) {
        if (status_word[i] != 1) {
            error_driver_map_[uint8_t(i)] = status_word[i];
            robot_error_state_.driver_error = 1;
            res = false;
        }
    }
    if (robot_error_state_.driver_error == 0) {
        error_driver_map_.clear();
    }
    return res;
}

bool SafeController::IsMotorTempertureNormal() {
    VecXf m_t = ri_ptr_->GetMotorTemperture();
    VecXf::Index max_idx, min_idx;
    float max_temp = m_t.maxCoeff(&max_idx);
    float min_temp = m_t.minCoeff(&min_idx);
    max_temp_ = max_temp;
    max_temp_idx_ = static_cast<int>(max_idx);
    if (run_cnt_ % 5000 == 0) {
        std::cout << "Motor Temperture: " << m_t.transpose() << std::endl;
        std::cout << "Max&Min:          " << max_idx << " : " << max_temp << "  |  " << min_idx << " : " << min_temp
                  << std::endl;
    }
    if (max_temp > 100) {
        robot_error_state_.motor_heat_warn = 1;
        return false;
    }
    robot_error_state_.motor_heat_warn = 0;
    return true;
}

bool SafeController::IsBatteryNormal() {
    std::vector<uint16_t> battery_data = ri_ptr_->GetBatteryData();
    if (battery_data[0] < 10) {
        robot_error_state_.battery_low_warn = 1;
        return false;
    }
    robot_error_state_.battery_low_warn = 0;
    return true;
}

bool SafeController::IsUserCommandNormal() {
    double cmd_ts_ = uc_ptr_->GetUserCommand()->time_stamp;
    if (cmd_check_flag_) {
        cmd_check_flag_ = false;
        last_cmd_ts_ = cmd_ts_;
        cmd_check_time_ = current_time_;
    }
    robot_error_state_.command_heartbeat_overtime = 0;
    if (last_cmd_ts_ != cmd_ts_) {
        last_cmd_ts_ = cmd_ts_;
        cmd_check_time_ = current_time_;
    }
    if (current_time_ - cmd_check_time_ > 1000.0) {
        robot_error_state_.command_heartbeat_overtime = 1;
        return false;
    }
    return true;
}

void SafeController::PrintRobotErrorState() {
    std::cout << "Error occurred!" << std::endl;

    if (robot_error_state_.imu_num_error) {
        std::cout << "IMU number error: invalid IMU data count | "
                  << ri_ptr_->GetImuRpy().transpose() << " | "
                  << ri_ptr_->GetImuAcc().transpose() << " | "
                  << ri_ptr_->GetImuOmega().transpose() << std::endl;
    }
    if (robot_error_state_.imu_update_overtime) {
        std::cout << "IMU update overtime: no IMU data received since timestamp " << last_imu_ts_ << std::endl;
    }
    if (robot_error_state_.command_heartbeat_overtime) {
        std::cout << "Heartbeat overtime: lost communication with controller (no heartbeat signal received)" << std::endl;
    }
    if (robot_error_state_.driver_error) {
        std::cout << "Driver error: motor driver reported fault(s):" << std::endl;
        for (const auto& pair : error_driver_map_) {
            std::cout << "  Driver " << int(pair.first) << ": error code 0x" << std::hex << std::uppercase
                      << int(pair.second) << std::dec << std::endl;
        }
    }
    if (robot_error_state_.motor_heat_warn) {
        std::cout << "Motor overheat warning: motor " << max_temp_idx_ << " reached " << max_temp_ << "°C" << std::endl;
    }
    if (robot_error_state_.joint_num_error) {
        std::cout << "Joint number error: mismatched joint count | pos: "
                  << ri_ptr_->GetJointPosition().transpose() << " | vel: "
                  << ri_ptr_->GetJointVelocity().transpose() << " | tau: "
                  << ri_ptr_->GetJointTorque().transpose() << std::endl;
    }
    if (robot_error_state_.joint_update_error) {
        std::cout << "Joint update error: no joint data update (current_time 0x" << std::hex << current_time_
                  << " vs last_check 0x" << ri_check_time_ << ")" << std::dec << std::endl;
    }
    if (robot_error_state_.battery_low_warn) {
        std::cout << "Battery low warning: battery voltage/level critically low" << std::endl;
    }
    if (robot_error_state_.battery_heat_warn) {
        std::cout << "Battery overheat warning: battery temperature too high" << std::endl;
    }
    if (robot_error_state_.cpu_heat_warn) {
        std::cout << "CPU overheat warning: CPU temperature exceeds safe limit" << std::endl;
    }
    if (robot_error_state_.cpu_freq_warn) {
        std::cout << "CPU frequency warning: CPU throttling due to thermal or power limits" << std::endl;
    }
}

void SafeController::Run() {
    int tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd == -1) return;

    struct itimerspec time_intv{};
    time_intv.it_value.tv_sec = 1;
    time_intv.it_value.tv_nsec = 1000 * 1000;
    time_intv.it_interval.tv_sec = 0;
    time_intv.it_interval.tv_nsec = time_intv.it_value.tv_nsec;
    timerfd_settime(tfd, 0, &time_intv, NULL);

    int efd = epoll_create1(0);
    if (efd == -1) {
        close(tfd);
        return;
    }

    auto* evptr = static_cast<struct epoll_event*>(std::calloc(1, sizeof(struct epoll_event)));
    if (evptr == NULL) {
        close(tfd);
        close(efd);
        return;
    }

    struct epoll_event ev{};
    ev.data.fd = tfd;
    ev.events = EPOLLIN;
    epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev);

    uint64_t value = 0;
    while (start_thread_flag_) {
        int fds = epoll_wait(efd, evptr, 1, -1);
        (void)fds;
        if (evptr[0].events & EPOLLIN) {
            int ret = read(evptr->data.fd, &value, sizeof(uint64_t));
            if (ret == -1) {
                continue;
            }
        }
        run_cnt_++;
        current_time_ = GetTimestampMs() / 1000.0;
        if (!IsDriverStatusNormal()) {
            usr_cmd_->safe_control_mode = 2;
            driver_error_ts_ = current_time_;
            std::cout << "Driver status error!" << std::endl;
        }
        if (!IsJointDataNormal()) {
            usr_cmd_->safe_control_mode = 3;
            joint_data_error_ts_ = current_time_;
            std::cout << "Joint data error!" << std::endl;
        }
        if (run_cnt_ % 1000 == 0 && !IsMotorTempertureNormal()) {
            usr_cmd_->safe_control_mode = 2;
            std::cout << "Motor temperture error!" << std::endl;
        }
        if (!IsImuDataNormal()) {
            std::cout << "IMU error!" << std::endl;
            usr_cmd_->safe_control_mode = 2;
        }
        if (last_error_code_ != robot_error_state_.error_code) {
            if (robot_error_state_.error_code != 0) {
                std::cout << "========== error_code ========>> "
                          << std::hex << robot_error_state_.error_code << std::dec << std::endl;
                PrintRobotErrorState();
            }
            last_error_code_ = robot_error_state_.error_code;
        }
    }

    std::free(evptr);
    close(efd);
    close(tfd);
}

void SafeController::Stop() {
    start_thread_flag_ = false;
    if (judge_thread_.joinable()) {
        judge_thread_.join();
    }
}
