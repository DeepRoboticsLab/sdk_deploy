#pragma once

#include "common_types.h"
#include "robot_interface.h"
#include "dds_types.h"
#include <memory>
#include <vector>

using namespace dds;

struct JointConfig {
    float dir;
    float offset;
};

class DdsInterface : public interface::RobotInterface {
protected:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    double ri_ts_{0}, imu_ts_{0};
    Vec3f omega_body_, rpy_, acc_;
    VecXf joint_pos_, joint_vel_, joint_tau_;
    VecXf motor_temperture_, driver_temperture_;
    float* pos_offset_{nullptr};
    float* joint_dir_{nullptr};
    bool* data_updated_{nullptr};
    uint16_t* control_word{nullptr};

    JointConfig* joint_config_{nullptr};
    std::vector<uint16_t> driver_status_;
    std::vector<uint16_t> joint_data_id_;
    BatteryInfo_dds battery_info_[2];
    std::vector<uint16_t> battery_data_;

    double time_stamp_{0};
    float remain_bat{0};

    bool IsDataUpdatedFinished();
    void ResetPositionOffset();
    void SpinSomeNode();
    void PublishJointCommand(const Eigen::Matrix<float, Eigen::Dynamic, 5>& input,
                             bool force_zero_wheel_kp,
                             bool log_publish);

public:
    int run_cnt_ = 0;

    DdsInterface(const std::string& robot_name, const int& dof_num);
    ~DdsInterface() override;

    void Start() override {}
    void Stop() override {}
    double GetInterfaceTimeStamp() override { return ri_ts_; }
    VecXf GetJointPosition() override { return joint_pos_; }
    VecXf GetJointVelocity() override { return joint_vel_; }
    VecXf GetJointTorque() override { return joint_tau_; }
    Vec3f GetImuRpy() override { return rpy_; }
    Vec3f GetImuAcc() override { return acc_; }
    Vec3f GetImuOmega() override { return omega_body_; }
    VecXf GetContactForce() override { return VecXf::Zero(4); }

    virtual void ResetJointError();
    void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) override;

    VecXf GetMotorTemperture() override { return motor_temperture_; }
    VecXf GetDriverTemperture() override { return driver_temperture_; }
    double GetImuTimestamp() override { return imu_ts_; }
    std::vector<uint16_t> GetBatteryData() override { return battery_data_; }
    std::vector<uint16_t> GetDriverStatusWord() override { return driver_status_; }
    std::vector<uint16_t> GetJointDataID() override { return joint_data_id_; }
    void RefreshRobotData() override {}
};
