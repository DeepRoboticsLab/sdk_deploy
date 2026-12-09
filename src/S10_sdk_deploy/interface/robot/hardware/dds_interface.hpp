/**
 * @file dds_hardware_interface.hpp
 * @brief hardware interface for dds
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */

#pragma once

#include "common_types.h"
#include "robot_interface.h"
#include "dds_types.h"

#include <cstdint>
#include <vector>

using namespace dds;

struct JointConfig {
    float dir;
    float offset;
};

struct drdds__msg__JointsData;
struct drdds__msg__ImuData;
struct drdds__msg__BatteryData;

class DdsInterface : public interface::RobotInterface {
protected:
    double ri_ts_ = 0., imu_ts_ = 0.;
    Vec3f omega_body_, rpy_, acc_;
    VecXf joint_pos_, joint_vel_, joint_tau_;
    VecXf motor_temperture_, driver_temperture_;
    float *pos_offset_;
    float *joint_dir_;
    bool *data_updated_;
    uint16_t *control_word;

    JointConfig *joint_config_;
    std::vector<uint16_t> driver_status_;
    std::vector<uint16_t> joint_data_id_;
    BatteryInfo_dds battery_info_[2];
    std::vector<uint16_t> battery_data_;

    double time_stamp_;
    float remain_bat;

    RclNode::Publisher joint_cmd_pub_;
    RclNode::Subscription joint_data_sub_;
    RclNode::Subscription imu_data_sub_;
    RclNode::Subscription health_data_sub_;

    bool IsDataUpdatedFinished();
    virtual void ResetPositionOffset();

public:
    int run_cnt_ = 0;

    DdsInterface(const std::string &robot_name, const int &dof_num);
    ~DdsInterface() override;

    void Start() override;
    void Stop() override;
    double GetInterfaceTimeStamp() override;
    VecXf GetJointPosition() override;
    VecXf GetJointVelocity() override;
    VecXf GetJointTorque() override;
    Vec3f GetImuRpy() override;
    Vec3f GetImuAcc() override;
    Vec3f GetImuOmega() override;
    VecXf GetContactForce() override;
    void ResetJointError();
    void SetJointCommand(MatXf input) override;
    VecXf GetMotorTemperture() override;
    VecXf GetDriverTemperture() override;
    double GetImuTimestamp() override;
    std::vector<uint16_t> GetBatteryData() override;
    std::vector<uint16_t> GetDriverStatusWord() override;
    std::vector<uint16_t> GetJointDataID() override;
    void RefreshRobotData() override;

    void Handler(const drdds__msg__JointsData* msg);
    void HandlerIMU(const drdds__msg__ImuData* msg);
    void HandlerHealth(const drdds__msg__BatteryData* msg);
};
