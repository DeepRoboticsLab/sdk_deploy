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
#include <memory>
#include <string>
#include <vector>

using namespace dds;

struct JointConfig {
    float dir;
    float offset;
};


class DdsInterface : public interface::RobotInterface{
protected:
    struct RosImpl;
    std::unique_ptr<RosImpl> ros_impl_;

    double ri_ts_, imu_ts_;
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

    bool IsDataUpdatedFinished();
    void ResetPositionOffset();

public:
    int run_cnt_ = 0;

    DdsInterface(const std::string &robot_name, const int &dof_num);
    virtual ~DdsInterface();

    virtual void Start() override;
    virtual void Stop() override;

    virtual double GetInterfaceTimeStamp() override;
    virtual VecXf GetJointPosition() override;
    virtual VecXf GetJointVelocity() override;
    virtual VecXf GetJointTorque() override;
    virtual Vec3f GetImuRpy() override;
    virtual Vec3f GetImuAcc() override;
    virtual Vec3f GetImuOmega() override;
    virtual VecXf GetContactForce() override;

    virtual void ResetJointError();
    virtual void SetJointCommand(JointCmdMat input) override;

    virtual VecXf GetMotorTemperture() override;
    virtual VecXf GetDriverTemperture() override;
    virtual double GetImuTimestamp() override;
    virtual std::vector<uint16_t> GetBatteryData() override;
    virtual std::vector<uint16_t> GetDriverStatusWord() override;
    virtual std::vector<uint16_t> GetJointDataID() override;
    virtual void RefreshRobotData() override;
};
