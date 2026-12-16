/**
 * @file safe_controller.hpp
 * @brief safe controller to make robot safe
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */

#pragma once

#include "robot_interface.h"
#include "user_command_interface.h"
#include "posix_sync.hpp"
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

union RobotErrorState {
    struct {
        uint32_t imu_num_error: 1;
        uint32_t imu_update_overtime: 1;
        uint32_t command_heartbeat_overtime: 1;
        uint32_t driver_error: 1;
        uint32_t motor_heat_warn: 1;
        uint32_t joint_num_error: 1;
        uint32_t joint_update_error: 1;
        uint32_t battery_low_warn: 1;
        uint32_t battery_heat_warn: 1;
        uint32_t cpu_heat_warn: 1;
        uint32_t cpu_freq_warn: 1;
        uint32_t reserved: 21;
    };
    uint32_t error_code;
};

class SafeController {
private:
    RobotType robot_type_;
    std::shared_ptr<interface::RobotInterface> ri_ptr_;
    std::shared_ptr<interface::UserCommandInterface> uc_ptr_;
    s10_sync::PosixThread judge_thread_;
    int run_cnt_ = 0;

    double last_imu_ts_, imu_check_time_;
    bool imu_check_flag_ = true;

    double ri_check_time_, last_ri_ts_;
    VecXf last_joint_pos_, last_joint_vel_, last_joint_tau_;
    std::vector<int> joint_data_same_cnt_;
    bool joint_check_flag_ = true;

    float max_temp_;
    int max_temp_idx_;

    double last_cmd_ts_, cmd_check_time_;
    bool cmd_check_flag_ = true;

    types::UserCommand *usr_cmd_;
    std::atomic<bool> start_thread_flag_{false};

    double driver_error_ts_;
    double joint_data_error_ts_;
    double current_time_;

    RobotErrorState robot_error_state_;
    uint32_t last_error_code_;
    std::vector<std::pair<uint8_t, uint16_t>> error_driver_map_;
    uint32_t joint_update_state_;

    bool IsImuDataNormal();
    bool IsJointDataNormal();
    bool IsDriverStatusNormal();
    bool IsMotorTempertureNormal();
    bool IsBatteryNormal();
    bool IsUserCommandNormal();
    void PrintRobotErrorState();

public:
    SafeController(RobotType robot_type, const std::string &path);
    ~SafeController();

    void SetRobotDataSource(std::shared_ptr<interface::RobotInterface> ri);
    void SetUserCommandDataSource(std::shared_ptr<interface::UserCommandInterface> uc);
    void Start();
    void Run();
    void Stop();
};
