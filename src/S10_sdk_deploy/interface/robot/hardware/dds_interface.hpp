#pragma once

#include "common_types.h"
#include "robot_interface.h"
#include "dds_types.h"
#include "hardware/dds_ros2_endpoints.hpp"
#include <memory>

using namespace dds;

struct JointConfig {
    float dir;
    float offset;
};

class DdsInterface : public interface::RobotInterface {
protected:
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

    std::shared_ptr<s10_ros2::JointsCmdPublisherHandle> joint_cmd_pub_;
    std::shared_ptr<rclcpp::SubscriptionBase> joint_data_sub_;
    std::shared_ptr<rclcpp::SubscriptionBase> imu_data_sub_;
    std::shared_ptr<rclcpp::SubscriptionBase> health_data_sub_;

    bool IsDataUpdatedFinished();
    void ResetPositionOffset();

public:
    int run_cnt_ = 0;

    DdsInterface(const std::string &robot_name, const int &dof_num);
    virtual ~DdsInterface();

    virtual void Start();
    virtual void Stop();
    virtual double GetInterfaceTimeStamp();
    virtual VecXf GetJointPosition();
    virtual VecXf GetJointVelocity();
    virtual VecXf GetJointTorque();
    virtual Vec3f GetImuRpy();
    virtual Vec3f GetImuAcc();
    virtual Vec3f GetImuOmega();
    virtual VecXf GetContactForce();
    virtual void ResetJointError();
    virtual void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input);
    virtual VecXf GetMotorTemperture();
    virtual VecXf GetDriverTemperture();
    virtual double GetImuTimestamp();
    virtual std::vector<uint16_t> GetBatteryData();
    virtual std::vector<uint16_t> GetDriverStatusWord();
    virtual std::vector<uint16_t> GetJointDataID();
    virtual void RefreshRobotData();

    void OnJointsData(const s10_ros2::JointsDataSample& sample);
    void OnImuData(const s10_ros2::ImuDataSample& sample);
    void OnBatteryData(const s10_ros2::BatteryDataSample& sample);
};
