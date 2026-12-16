#include "safe_controller.hpp"
#include "basic_function.hpp"

#include <cstdio>
#include <cstdlib>
#include <sys/epoll.h>
#include <sys/timerfd.h>
#include <unistd.h>

namespace {
void PrintFloatVec(const float* data, int n) {
    for (int i = 0; i < n; ++i) {
        if (i > 0) std::printf(" ");
        std::printf("%g", data[i]);
    }
}
}  // namespace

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
        if (s10_math::is_nan(rpy(i)) || s10_math::is_nan(acc(i)) || s10_math::is_nan(omg(i))) {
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
    static bool first_flag = false;
    if (last_ri_ts_ != ri_ts_) {
        last_ri_ts_ = ri_ts_;
        ri_check_time_ = current_time_;
        first_flag = true;
    }
    (void)first_flag;

    robot_error_state_.joint_num_error = 0;
    joint_update_state_ = 0;
    for (int i = 0; i < joint_pos.size(); ++i) {
        if (s10_math::is_nan(joint_pos(i)) || s10_math::is_nan(joint_vel(i)) || s10_math::is_nan(joint_tau(i))) {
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
        std::printf("joint_pos: "); PrintFloatVec(joint_pos.data(), joint_pos.size()); std::printf("\n");
        std::printf("joint_vel: "); PrintFloatVec(joint_vel.data(), joint_vel.size()); std::printf("\n");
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
            uint8_t key = uint8_t(i);
            bool updated = false;
            for (auto& kv : error_driver_map_) {
                if (kv.first == key) {
                    kv.second = status_word[i];
                    updated = true;
                    break;
                }
            }
            if (!updated) {
                error_driver_map_.emplace_back(key, status_word[i]);
            }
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
    max_temp_idx_ = max_idx;
    if (run_cnt_ % 5000 == 0) {
        std::printf("Motor Temperture: "); PrintFloatVec(m_t.data(), m_t.size()); std::printf("\n");
        std::printf("Max&Min:          %d : %g  |  %d : %g\n", max_idx, max_temp, min_idx, min_temp);
        std::fflush(stdout);
    }
    if (max_temp > 100) {
        robot_error_state_.motor_heat_warn = 1;
        return false;
    } else {
        robot_error_state_.motor_heat_warn = 0;
    }

    return true;
}

bool SafeController::IsBatteryNormal() {
    std::vector<uint16_t> battery_data = ri_ptr_->GetBatteryData();
    if (battery_data[0] < 10) {
        robot_error_state_.battery_low_warn = 1;
        return false;
    } else {
        robot_error_state_.battery_low_warn = 0;
    }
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
    std::printf("Error occurred!\n");

    if (robot_error_state_.imu_num_error) {
        Vec3f rpy = ri_ptr_->GetImuRpy();
        Vec3f acc = ri_ptr_->GetImuAcc();
        Vec3f omg = ri_ptr_->GetImuOmega();
        std::printf("IMU number error: invalid IMU data count | ");
        PrintFloatVec(rpy.data(), 3); std::printf(" | ");
        PrintFloatVec(acc.data(), 3); std::printf(" | ");
        PrintFloatVec(omg.data(), 3); std::printf("\n");
    }

    if (robot_error_state_.imu_update_overtime) {
        std::printf("IMU update overtime: no IMU data received since timestamp %g\n", last_imu_ts_);
    }

    if (robot_error_state_.command_heartbeat_overtime) {
        std::printf("Heartbeat overtime: lost communication with controller (no heartbeat signal received)\n");
    }

    if (robot_error_state_.driver_error) {
        std::printf("Driver error: motor driver reported fault(s):\n");
        for (const auto &pair : error_driver_map_) {
            std::printf("  Driver %d: error code 0x%X\n", int(pair.first), int(pair.second));
        }
    }

    if (robot_error_state_.motor_heat_warn) {
        std::printf("Motor overheat warning: motor %d reached %g°C\n", max_temp_idx_, max_temp_);
    }

    if (robot_error_state_.joint_num_error) {
        VecXf pos = ri_ptr_->GetJointPosition();
        VecXf vel = ri_ptr_->GetJointVelocity();
        VecXf tau = ri_ptr_->GetJointTorque();
        std::printf("Joint number error: mismatched joint count | pos: ");
        PrintFloatVec(pos.data(), pos.size()); std::printf(" | vel: ");
        PrintFloatVec(vel.data(), vel.size()); std::printf(" | tau: ");
        PrintFloatVec(tau.data(), tau.size()); std::printf("\n");
    }

    if (robot_error_state_.joint_update_error) {
        std::printf("Joint update error: no joint data update (current_time %g vs last_check %g)\n",
                    current_time_, ri_check_time_);
    }

    if (robot_error_state_.battery_low_warn) {
        std::printf("Battery low warning: battery voltage/level critically low\n");
    }

    if (robot_error_state_.battery_heat_warn) {
        std::printf("Battery overheat warning: battery temperature too high\n");
    }

    if (robot_error_state_.cpu_heat_warn) {
        std::printf("CPU overheat warning: CPU temperature exceeds safe limit\n");
    }

    if (robot_error_state_.cpu_freq_warn) {
        std::printf("CPU frequency warning: CPU throttling due to thermal or power limits\n");
    }
    std::fflush(stdout);
}

SafeController::SafeController(RobotType robot_type, const std::string &path) : robot_type_(robot_type) {
    (void)path;
    robot_error_state_.error_code = 0;
    last_error_code_ = 0;
    error_driver_map_.clear();
}

SafeController::~SafeController() {
    Stop();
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
    start_thread_flag_.store(true);
    judge_thread_.StartMember<SafeController, &SafeController::Run>(this);
}

void SafeController::Run() {
    int tfd;
    int efd;
    int fds;
    uint64_t value;
    struct epoll_event ev, *evptr;
    struct itimerspec time_intv;

    tfd = timerfd_create(CLOCK_MONOTONIC, 0);
    if (tfd == -1) return;

    time_intv.it_value.tv_sec = 1;
    time_intv.it_value.tv_nsec = 1000 * 1000;
    time_intv.it_interval.tv_sec = 0;
    time_intv.it_interval.tv_nsec = time_intv.it_value.tv_nsec;

    timerfd_settime(tfd, 0, &time_intv, NULL);

    efd = epoll_create1(0);
    if (efd == -1) {
        close(tfd);
        return;
    }

    evptr = (struct epoll_event *) calloc(1, sizeof(struct epoll_event));
    if (evptr == NULL) {
        close(tfd);
        close(efd);
        return;
    }

    ev.data.fd = tfd;
    ev.events = EPOLLIN;
    epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev);
    while (start_thread_flag_.load()) {
        fds = epoll_wait(efd, evptr, 1, 20);
        if (fds <= 0) {
            continue;
        }
        if (evptr[0].events & EPOLLIN) {
            int ret = read(evptr->data.fd, &value, sizeof(uint64_t));
            if (ret == -1) {
                continue;
            }
        }
        run_cnt_++;
        current_time_ = GetTimestampMs() / 1000;
        if (!IsDriverStatusNormal()) {
            usr_cmd_->safe_control_mode = 2;
            driver_error_ts_ = current_time_;
            std::printf("Driver status error!\n");
        }
        if (!IsJointDataNormal()) {
            usr_cmd_->safe_control_mode = 3;
            joint_data_error_ts_ = current_time_;
            std::printf("Joint data error!\n");
        }
        if (run_cnt_ % 1000 == 0 && !IsMotorTempertureNormal()) {
            usr_cmd_->safe_control_mode = 2;
            std::printf("Motor temperture error!\n");
        }
        if (!IsImuDataNormal()) {
            std::printf("IMU error!\n");
            usr_cmd_->safe_control_mode = 2;
        }
        if (last_error_code_ != robot_error_state_.error_code) {
            if (robot_error_state_.error_code != 0) {
                std::printf("========== error_code ========>> %x\n", robot_error_state_.error_code);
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
    start_thread_flag_.store(false);
    judge_thread_.Join();
}
