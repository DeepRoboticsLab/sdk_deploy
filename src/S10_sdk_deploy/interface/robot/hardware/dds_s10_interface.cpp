#include "dds_interface.hpp"
#include "s10_interface.hpp"
#include "basic_function.hpp"

#include <rclcpp/executors.hpp>
#include <cstring>

using interface::BATTERY_DATA_SIZE;

bool DdsInterface::IsDataUpdatedFinished() {
    bool res = data_updated_[0];
    for (int i = 0; i < dof_num_; ++i) res = res & data_updated_[i];
    return res;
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
        rclcpp::spin_some(this->get_node());
        current_joint_pos = this->GetJointPosition();
        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i)) data_updated_[i] = true;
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
            pos_offset_[i] += 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 90. / 180. * M_PI) {
            pos_offset_[i] -= 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

DdsInterface::DdsInterface(const std::string &robot_name, const int &dof_num)
    : RobotInterface(robot_name, dof_num) {
    std::cout << robot_name << " is using Ecan Hardware Interface" << std::endl;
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
    battery_data_.resize(BATTERY_DATA_SIZE);

    joint_cmd_pub_ = dds_endpoints::CreateJointsCmdPublisher(node_);
    joint_data_sub_ = dds_endpoints::CreateJointsDataSubscription(
        node_, dof_num_,
        [this](const dds_endpoints::JointStateSample* samples, int n, double stamp) {
            ++run_cnt_;
            for (int i = 0; i < n; ++i) {
                joint_pos_(i) = samples[i].position * joint_dir_[i] + pos_offset_[i] / 180. * M_PI;
                joint_vel_(i) = samples[i].velocity * joint_dir_[i];
                joint_tau_(i) = samples[i].torque * joint_dir_[i];
                motor_temperture_(i) = samples[i].motion_temp;
                driver_temperture_(i) = samples[i].driver_temp;
                driver_status_[i] = samples[i].status_word;
                joint_data_id_[i] = static_cast<uint16_t>(run_cnt_);
            }
            ri_ts_ = stamp;
        });
    imu_data_sub_ = dds_endpoints::CreateImuDataSubscription(
        node_,
        [this](const dds_endpoints::ImuSample& s) {
            rpy_ << s.roll, s.pitch, s.yaw;
            acc_ << s.acc_x, s.acc_y, s.acc_z;
            omega_body_ << s.omega_x, s.omega_y, s.omega_z;
            imu_ts_ = s.stamp_sec;
        });
    health_data_sub_ = dds_endpoints::CreateBatteryDataSubscription(
        node_,
        [this](uint8_t level) {
            battery_data_[0] = level;
            remain_bat = battery_data_[0] / 100;
            battery_info_[0].battery_level = level;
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

void DdsInterface::Start() {}
void DdsInterface::Stop() {}
double DdsInterface::GetInterfaceTimeStamp() { return ri_ts_; }
VecXf DdsInterface::GetJointPosition() { return joint_pos_; }
VecXf DdsInterface::GetJointVelocity() { return joint_vel_; }
VecXf DdsInterface::GetJointTorque() { return joint_tau_; }
Vec3f DdsInterface::GetImuRpy() { return rpy_; }
Vec3f DdsInterface::GetImuAcc() { return acc_; }
Vec3f DdsInterface::GetImuOmega() { return omega_body_; }
VecXf DdsInterface::GetContactForce() { return VecXf::Zero(4); }

void DdsInterface::ResetJointError() {
    std::vector<dds_endpoints::JointCmdSample> samples(dof_num_);
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < dof_num_; ++i) samples[i] = {0.f, 0.f, 0.f, 0.f, 0.f, control_word[j]};
        std::cout << "ResetJointError publish!! \n" << std::endl;
        joint_cmd_pub_->Publish(samples.data(), dof_num_);
        usleep(10 * 1000);
    }
}

void DdsInterface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    joint_cmd_ = input;
    std::vector<dds_endpoints::JointCmdSample> samples(dof_num_);
    for (int i = 0; i < dof_num_; ++i) {
        samples[i].position = (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        samples[i].velocity = input(i, 3) * joint_dir_[i];
        samples[i].torque = input(i, 4) * joint_dir_[i];
        samples[i].kp = input(i, 0);
        samples[i].kd = input(i, 2);
        samples[i].control_word = kIndexMotorControl;
    }
    std::cout << "SetJointCommand publish!! \n" << std::endl;
    joint_cmd_pub_->Publish(samples.data(), dof_num_);
}

VecXf DdsInterface::GetMotorTemperture() { return motor_temperture_; }
VecXf DdsInterface::GetDriverTemperture() { return driver_temperture_; }
double DdsInterface::GetImuTimestamp() { return imu_ts_; }
std::vector<uint16_t> DdsInterface::GetBatteryData() { return battery_data_; }
std::vector<uint16_t> DdsInterface::GetDriverStatusWord() { return driver_status_; }
std::vector<uint16_t> DdsInterface::GetJointDataID() { return joint_data_id_; }
void DdsInterface::RefreshRobotData() {}

void S10Interface::ResetPositionOffset() {
    std::memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));

    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished()) {
        ++cnt;
        usleep(1000);
        rclcpp::spin_some(this->get_node());
        current_joint_pos = this->GetJointPosition();
        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i) &&
                !std::isnan(current_joint_pos(i))) {
                data_updated_[i] = true;
                std::cout << "joint " << i << " data updated at " << cnt << " cnt!" << std::endl;
            }
        }
        last_joint_pos = current_joint_pos;
        if (cnt > 10000) {
            for (int i = 0; i < dof_num_; ++i) std::cout << i << " :" << data_updated_[i] << std::endl;
            std::cout << "joint data update is not finished\n";
        }
    }
    for (int i = 1; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -140. / 180. * M_PI) {
            pos_offset_[i] += 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 140. / 180. * M_PI) {
            pos_offset_[i] -= 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 2; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -164. / 180. * M_PI) {
            pos_offset_[i] += 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 164. / 180. * M_PI) {
            pos_offset_[i] -= 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

S10Interface::S10Interface(const std::string &robot_name) : DdsInterface(robot_name, 16) {
    battery_data_.resize(2 * BATTERY_DATA_SIZE);
    float init_pos_offset[16] = {
        -35, -145, 156, 0.,
         35, -145, 156, 0,
        -35,  145, -156, 0,
         35,  145, -156, 0};
    float joint_dir[16] = {
         1,  1, -1,  1,
         1, -1,  1, -1,
        -1,  1, -1,  1.,
        -1, -1,  1, -1};
    for (int i = 0; i < dof_num_; ++i) {
        pos_offset_[i] = init_pos_offset[i];
        joint_dir_[i] = joint_dir[i];
        data_updated_[i] = false;
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

S10Interface::~S10Interface() = default;
void S10Interface::Start() { time_stamp_ = GetTimestampMs(); ResetPositionOffset(); }
void S10Interface::Stop() {}

void S10Interface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    std::vector<dds_endpoints::JointCmdSample> samples(dof_num_);
    for (int i = 0; i < dof_num_; ++i) {
        samples[i].position = (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        samples[i].velocity = input(i, 3) * joint_dir_[i];
        samples[i].torque = input(i, 4) * joint_dir_[i];
        samples[i].kp = (i % 4 == 3) ? 0.0f : input(i, 0);
        samples[i].kd = input(i, 2);
        samples[i].control_word = kIndexMotorControl;
    }
    joint_cmd_pub_->Publish(samples.data(), dof_num_);
}
