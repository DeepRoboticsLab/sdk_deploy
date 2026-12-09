#include "safe_controller.hpp"

#include "basic_function.hpp"
#include "robot_interface.h"
#include "user_command_interface.h"

#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
template <typename Vec>
void PrintTransposeVec(const Vec& v) {
    for (typename Vec::Index i = 0; i < v.size(); ++i) {
        std::printf(i == 0 ? "%g" : " %g", v(i));
    }
}
}  // namespace

SafeController::SafeController(RobotType robot_type, const std::string& path)
    : robot_type_(robot_type) {
    robot_error_state_.error_code = 0;
    last_error_code_ = 0;
    error_driver_map_.clear();
}

void SafeController::SetRobotDataSource(std::shared_ptr<interface::RobotInterface> ri) {
    ri_ptr_ = ri;
    joint_data_same_cnt_.resize(ri_ptr_->dof_num_, 0);
}

void SafeController::SetUserCommandDataSource(std::shared_ptr<interface::UserCommandInterface> uc) {
    uc_ptr_ = uc;
    usr_cmd_ = uc_ptr_->GetUserCommand();
}

void SafeController::Start() {
    start_thread_flag_ = true;
    judge_thread_ = std::thread(&SafeController::Run, this);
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
        std::printf("========== imu lag warning ========>> %g\n", current_time_ - imu_check_time_);
        std::fflush(stdout);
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
    if (joint_check_flag_) {
        joint_check_flag_ = false;
        last_ri_ts_ = ri_ts_;
        last_joint_pos_ = joint_pos;
        last_joint_vel_ = joint_vel;
        last_joint_tau_ = joint_tau;
    }
    bool res = true;
    robot_error_state_.joint_update_error = 0;
    static bool first_flag = false;
    if (last_ri_ts_ != ri_ts_) {
        last_ri_ts_ = ri_ts_;
        ri_check_time_ = current_time_;
        first_flag = true;
    }

    robot_error_state_.joint_num_error = 0;
    joint_update_state_ = 0;
    for (int i = 0; i < joint_pos.size(); ++i) {
        if (std::isnan(joint_pos(i)) || std::isnan(joint_vel(i)) || std::isnan(joint_tau(i))) {
            robot_error_state_.joint_num_error = 1;
            res = false;
        }
        if (joint_pos(i) == last_joint_pos_(i)
            && joint_vel(i) == last_joint_vel_(i)
            && joint_tau(i) == last_joint_tau_(i)) {
            joint_data_same_cnt_[i]++;
        } else {
            joint_data_same_cnt_[i] = 0;
        }
    }
    last_joint_pos_ = joint_pos;
    last_joint_vel_ = joint_vel;
    last_joint_tau_ = joint_tau;
    if (run_cnt_ % 5000 == 0) {
        std::printf("joint_pos: ");
        PrintTransposeVec(joint_pos);
        std::puts("");
        std::fflush(stdout);
        std::printf("joint_vel: ");
        PrintTransposeVec(joint_vel);
        std::puts("");
        std::fflush(stdout);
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
    if (robot_error_state_.driver_error == 0) error_driver_map_.clear();
    return res;
}

bool SafeController::IsMotorTempertureNormal() {
    VecXf m_t = ri_ptr_->GetMotorTemperture();
    VecXf::Index max_idx, min_idx;
    float max_temp = m_t.maxCoeff(&max_idx);
    float min_temp = m_t.minCoeff(&min_idx);
    max_temp_ = max_temp;
    max_temp_idx_ = max_idx;
    if (run_cnt_ % 5000 == 0) {
        std::printf("Motor Temperture: ");
        PrintTransposeVec(m_t);
        std::puts("");
        std::fflush(stdout);
        std::printf("Max&Min:          %d : %g  |  %d : %g\n", max_idx, max_temp, min_idx, min_temp);
        std::fflush(stdout);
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
    std::puts("Error occurred!");
    std::fflush(stdout);
    if (robot_error_state_.imu_num_error) {
        std::printf("IMU number error: invalid IMU data count | ");
        PrintTransposeVec(ri_ptr_->GetImuRpy());
        std::printf(" | ");
        PrintTransposeVec(ri_ptr_->GetImuAcc());
        std::printf(" | ");
        PrintTransposeVec(ri_ptr_->GetImuOmega());
        std::puts("");
        std::fflush(stdout);
    }
    if (robot_error_state_.imu_update_overtime) {
        std::printf("IMU update overtime: no IMU data received since timestamp %g\n", last_imu_ts_);
        std::fflush(stdout);
    }
    if (robot_error_state_.command_heartbeat_overtime) {
        std::puts("Heartbeat overtime: lost communication with controller (no heartbeat signal received)");
        std::fflush(stdout);
    }
    if (robot_error_state_.driver_error) {
        std::puts("Driver error: motor driver reported fault(s):");
        std::fflush(stdout);
        for (const auto& pair : error_driver_map_) {
            std::printf("  Driver %d: error code 0x%X\n", int(pair.first), static_cast<unsigned int>(pair.second));
            std::fflush(stdout);
        }
    }
    if (robot_error_state_.motor_heat_warn) {
        std::printf("Motor overheat warning: motor %d reached %g°C\n", max_temp_idx_, max_temp_);
        std::fflush(stdout);
    }
    if (robot_error_state_.joint_num_error) {
        std::printf("Joint number error: mismatched joint count | pos: ");
        PrintTransposeVec(ri_ptr_->GetJointPosition());
        std::printf(" | vel: ");
        PrintTransposeVec(ri_ptr_->GetJointVelocity());
        std::printf(" | tau: ");
        PrintTransposeVec(ri_ptr_->GetJointTorque());
        std::puts("");
        std::fflush(stdout);
    }
    if (robot_error_state_.joint_update_error) {
        std::printf("Joint update error: no joint data update (current_time 0x%g vs last_check 0x%g)\n",
                    current_time_, ri_check_time_);
        std::fflush(stdout);
    }
    if (robot_error_state_.battery_low_warn) {
        std::puts("Battery low warning: battery voltage/level critically low");
        std::fflush(stdout);
    }
    if (robot_error_state_.battery_heat_warn) {
        std::puts("Battery heat warning: battery temperature critically high");
        std::fflush(stdout);
    }
    if (robot_error_state_.cpu_heat_warn) {
        std::puts("CPU temperature exceeds safe limit");
        std::fflush(stdout);
    }
    if (robot_error_state_.cpu_freq_warn) {
        std::puts("CPU frequency throttled due to thermal or power limits");
        std::fflush(stdout);
    }
}

void SafeController::Run() {
    int tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd == -1) return;

    struct itimerspec time_intv{};
    time_intv.it_value.tv_sec = 0;
    time_intv.it_value.tv_nsec = 1000 * 1000;
    time_intv.it_interval = time_intv.it_value;
    timerfd_settime(tfd, 0, &time_intv, nullptr);

    int efd = epoll_create1(0);
    if (efd == -1) {
        close(tfd);
        return;
    }
    auto* evptr = static_cast<struct epoll_event*>(calloc(1, sizeof(struct epoll_event)));
    if (evptr == nullptr) {
        close(efd);
        close(tfd);
        return;
    }
    struct epoll_event ev{};
    ev.data.fd = tfd;
    ev.events = EPOLLIN;
    epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev);

    while (start_thread_flag_) {
        int fds = epoll_wait(efd, evptr, 1, -1);
        if (fds < 0) continue;
        if (evptr[0].events & EPOLLIN) {
            uint64_t value = 0;
            int ret = read(evptr[0].data.fd, &value, sizeof(value));
            if (ret == -1) continue;
        }
        run_cnt_++;
        current_time_ = GetTimestampMs() / 1000;
        if (!IsDriverStatusNormal()) {
            usr_cmd_->safe_control_mode = 2;
            driver_error_ts_ = current_time_;
            std::puts("Driver status error!");
            std::fflush(stdout);
        }
        if (!IsJointDataNormal()) {
            usr_cmd_->safe_control_mode = 3;
            joint_data_error_ts_ = current_time_;
            std::puts("Joint data error!");
            std::fflush(stdout);
        }
        if (run_cnt_ % 1000 == 0 && !IsMotorTempertureNormal()) {
            usr_cmd_->safe_control_mode = 2;
            std::puts("Motor temperture error!");
            std::fflush(stdout);
        }
        if (!IsImuDataNormal()) {
            std::puts("IMU error!");
            std::fflush(stdout);
            usr_cmd_->safe_control_mode = 2;
        }
        if (last_error_code_ != robot_error_state_.error_code) {
            if (robot_error_state_.error_code != 0) {
                std::printf("========== error_code ========>> %x\n",
                            static_cast<unsigned int>(robot_error_state_.error_code));
                std::fflush(stdout);
                PrintRobotErrorState();
            }
            last_error_code_ = robot_error_state_.error_code;
        }
    }
    free(evptr);
    close(efd);
    close(tfd);
}

void SafeController::Stop() {
    start_thread_flag_ = false;
    if (judge_thread_.joinable()) judge_thread_.join();
}
