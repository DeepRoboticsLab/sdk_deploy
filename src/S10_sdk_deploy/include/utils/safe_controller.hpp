/**
 * @file safe_controller.hpp
 * @brief safety monitoring for robot state and commands
 */
#pragma once

#include "common_types.h"
#include "custom_types.h"
using namespace types;

#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace interface {
class RobotInterface;
class UserCommandInterface;
}

union RobotErrorState {
    struct {
        uint32_t imu_num_error : 1;
        uint32_t imu_update_overtime : 1;
        uint32_t command_heartbeat_overtime : 1;
        uint32_t driver_error : 1;
        uint32_t motor_heat_warn : 1;
        uint32_t joint_num_error : 1;
        uint32_t joint_update_error : 1;
        uint32_t battery_low_warn : 1;
        uint32_t battery_heat_warn : 1;
        uint32_t cpu_heat_warn : 1;
        uint32_t cpu_freq_warn : 1;
        uint32_t reserved : 21;
    };
    uint32_t error_code;
};

class SafeController {
public:
    SafeController(RobotType robot_type, const std::string& path);
    ~SafeController() {}
    void SetRobotDataSource(std::shared_ptr<interface::RobotInterface> ri);
    void SetUserCommandDataSource(std::shared_ptr<interface::UserCommandInterface> uc);
    void Start();
    void Run();
    void Stop();

private:
    bool IsImuDataNormal();
    bool IsJointDataNormal();
    bool IsDriverStatusNormal();
    bool IsMotorTempertureNormal();
    bool IsBatteryNormal();
    bool IsUserCommandNormal();
    void PrintRobotErrorState();

    RobotType robot_type_;
    std::shared_ptr<interface::RobotInterface> ri_ptr_;
    std::shared_ptr<interface::UserCommandInterface> uc_ptr_;
    std::thread judge_thread_;
    int run_cnt_ = 0;

    double last_imu_ts_ = 0.0;
    double imu_check_time_ = 0.0;
    bool imu_check_flag_ = true;

    double ri_check_time_ = 0.0;
    double last_ri_ts_ = 0.0;
    VecXf last_joint_pos_;
    VecXf last_joint_vel_;
    VecXf last_joint_tau_;
    std::vector<int> joint_data_same_cnt_;
    bool joint_check_flag_ = true;

    float max_temp_ = 0.0f;
    int max_temp_idx_ = 0;

    double last_cmd_ts_ = 0.0;
    double cmd_check_time_ = 0.0;
    bool cmd_check_flag_ = true;

    types::UserCommand* usr_cmd_ = nullptr;
    bool start_thread_flag_ = false;

    double driver_error_ts_ = 0.0;
    double joint_data_error_ts_ = 0.0;
    double current_time_ = 0.0;

    RobotErrorState robot_error_state_{};
    uint32_t last_error_code_ = 0;
    std::map<uint8_t, uint16_t> error_driver_map_;
    uint32_t joint_update_state_ = 0;
};
