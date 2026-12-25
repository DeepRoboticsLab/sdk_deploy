#include "hardware/dds_interface.hpp"
#include "hardware/ros2_transport.hpp"
#include "basic_function.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <unistd.h>
#include <vector>

struct DdsInterface::Impl {
    // All ROS 2 transport state lives inside RobotInterface::transport_
};

DdsInterface::DdsInterface(const std::string& robot_name, const int& dof_num)
    : RobotInterface(robot_name, dof_num), impl_(std::make_unique<Impl>()) {
    std::cout << robot_name << " is using Ecan Hardware Interface" << std::endl;
    omega_body_.setZero();
    rpy_.setZero();
    acc_.setZero();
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
    battery_data_.resize(interface::BATTERY_DATA_SIZE);

    transport_->StartHardwareTopics(
        dof_num_,
        [this](const s10_ros2::RawJointSample* samples, int count, double stamp_sec) {
            ++run_cnt_;
            for (int i = 0; i < count; ++i) {
                joint_pos_(i) = samples[i].position * joint_dir_[i] +
                                pos_offset_[i] / 180.f * static_cast<float>(M_PI);
                joint_vel_(i) = samples[i].velocity * joint_dir_[i];
                joint_tau_(i) = samples[i].torque * joint_dir_[i];
                motor_temperture_(i) = samples[i].motion_temp;
                driver_temperture_(i) = samples[i].driver_temp;
                driver_status_[i] = samples[i].status_word;
                joint_data_id_[i] = uint16_t(run_cnt_);
            }
            ri_ts_ = stamp_sec;
        },
        [this](float r, float p, float y,
               float ax, float ay, float az,
               float wx, float wy, float wz,
               double stamp_sec) {
            rpy_ << r, p, y;
            acc_ << ax, ay, az;
            omega_body_ << wx, wy, wz;
            imu_ts_ = stamp_sec;
        },
        [this](float battery_level) {
            battery_data_[0] = uint8_t(battery_level);
            remain_bat = battery_data_[0] / 100.f;
            battery_info_[0].battery_level = battery_level;
        });

    sleep(1);

    control_word[0] = kIndexDisable;
    control_word[1] = kIndexErrorReset;
    control_word[2] = kIndexEnable;
    control_word[3] = kIndexGetStatusWord;
    ResetJointError();
}

DdsInterface::~DdsInterface() {
    delete[] pos_offset_;
    delete[] joint_dir_;
    delete[] data_updated_;
    delete[] joint_config_;
    delete[] control_word;
}

bool DdsInterface::IsDataUpdatedFinished() {
    bool res = data_updated_[0];
    for (int i = 0; i < dof_num_; ++i) {
        res = res & data_updated_[i];
    }
    return res;
}

void DdsInterface::SpinSomeNode() {
    transport_->SpinSome();
}

void DdsInterface::ResetPositionOffset() {
    std::memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));
    usleep(100 * 1000);
    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished()) {
        ++cnt;
        this->RefreshRobotData();
        SpinSomeNode();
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
    for (int i = 1; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -210. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.f;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 90. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.f;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

void DdsInterface::ResetJointError() {
    std::vector<s10_ros2::RawJointCmd> cmds(dof_num_);
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < dof_num_; ++i) {
            cmds[i] = {0.f, 0.f, 0.f, 0.f, 0.f, control_word[j]};
        }
        std::cout << "ResetJointError publish!! \n" << std::endl;
        transport_->PublishJointsCmd(cmds.data(), dof_num_);
        usleep(10 * 1000);
    }
}

void DdsInterface::PublishJointCommand(const Eigen::Matrix<float, Eigen::Dynamic, 5>& input,
                                       bool force_zero_wheel_kp,
                                       bool log_publish) {
    std::vector<s10_ros2::RawJointCmd> cmds(dof_num_);
    for (int i = 0; i < dof_num_; ++i) {
        cmds[i].position = (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        cmds[i].velocity = input(i, 3) * joint_dir_[i];
        cmds[i].torque = input(i, 4) * joint_dir_[i];
        cmds[i].kp = (force_zero_wheel_kp && (i % 4 == 3)) ? 0.f : input(i, 0);
        cmds[i].kd = input(i, 2);
        cmds[i].control_word = kIndexMotorControl;
    }
    if (log_publish) {
        std::cout << "SetJointCommand publish!! \n" << std::endl;
    }
    transport_->PublishJointsCmd(cmds.data(), dof_num_);
}

void DdsInterface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    joint_cmd_ = input;
    PublishJointCommand(input, false, true);
}
