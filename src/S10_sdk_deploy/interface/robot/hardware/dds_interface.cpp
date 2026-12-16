#include "hardware/dds_interface.hpp"
#include "hardware/s10_interface.hpp"
#include "basic_function.hpp"
#include "ros_node.hpp"

#include <cstdio>
#include <cstring>
#include <unistd.h>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rmw/types.h>

#include "drdds/msg/battery_data.h"
#include "drdds/msg/imu_data.h"
#include "drdds/msg/joints_data.h"
#include "drdds/msg/joints_data_cmd.h"

namespace interface {

RobotInterface::RobotInterface(const std::string& robot_name, int dof_num)
    : robot_name_(robot_name), dof_num_(dof_num) {
    start_flag_ = true;
    joint_cmd_ = JointCmdMat::Zero(dof_num_, 5);
    node_ = std::make_shared<s10_ros::Node>("rl_deploy");
}

RobotInterface::~RobotInterface() = default;

}  // namespace interface

struct DdsInterface::RosImpl {
    s10_ros::PublisherHandle joint_cmd_pub = nullptr;
    uint64_t joint_data_sub_id = 0;
    uint64_t imu_data_sub_id = 0;
    uint64_t health_data_sub_id = 0;
};

bool DdsInterface::IsDataUpdatedFinished() {
    bool res = data_updated_[0];
    for (int i = 0; i < dof_num_; ++i) {
        res = res & data_updated_[i];
    }
    return res;
}

void DdsInterface::ResetPositionOffset() {
    memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));
    usleep(100 * 1000);
    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished() && s10_ros::ok()) {
        ++cnt;
        this->RefreshRobotData();
        s10_ros::spin_some(this->get_node());
        current_joint_pos = this->GetJointPosition();

        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i)) {
                data_updated_[i] = true;
            }
        }
        last_joint_pos = current_joint_pos;
        usleep(1000);
        if (cnt == 10000) {
            std::printf("%p\njoint data update is not finished\n", static_cast<void*>(data_updated_));
        }
    }
    for (int i = 1; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -210. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::printf("joint %d offset is changed to %g\n", i, pos_offset_[i]);
        } else if (current_joint_pos(i) > 90. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
            std::printf("joint %d offset is changed to %g\n", i, pos_offset_[i]);
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

DdsInterface::DdsInterface(const std::string &robot_name, const int &dof_num)
    : RobotInterface(robot_name, dof_num), ros_impl_(std::make_unique<RosImpl>()) {
    std::printf("%s is using Ecan Hardware Interface\n", robot_name.c_str());
    std::fflush(stdout);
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

    ros_impl_->joint_cmd_pub = node_->CreatePublisher(
        "/JOINTS_CMD",
        ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsDataCmd),
        10);

    ros_impl_->joint_data_sub_id = node_->AddSubscription(
        "/JOINTS_DATA",
        ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsData),
        10,
        [](void* ud, rcl_subscription_t* sub) {
            auto* self = static_cast<DdsInterface*>(ud);
            drdds__msg__JointsData msg;
            drdds__msg__JointsData__init(&msg);
            rmw_message_info_t msg_info = rmw_get_zero_initialized_message_info();
            rcl_ret_t take_rc = RCL_RET_OK;
            while ((take_rc = rcl_take(sub, &msg, &msg_info, nullptr)) == RCL_RET_OK) {
                ++self->run_cnt_;
                for (int i = 0; i < self->dof_num_; ++i) {
                    self->joint_pos_(i) = msg.data.joints_data[i].position * self->joint_dir_[i] +
                                          self->pos_offset_[i] / 180. * M_PI;
                    self->joint_vel_(i) = msg.data.joints_data[i].velocity * self->joint_dir_[i];
                    self->joint_tau_(i) = msg.data.joints_data[i].torque * self->joint_dir_[i];
                    self->motor_temperture_(i) = float(msg.data.joints_data[i].motion_temp);
                    self->driver_temperture_(i) = float(msg.data.joints_data[i].driver_temp);
                    self->driver_status_[i] = msg.data.joints_data[i].status_word;
                    self->joint_data_id_[i] = uint16_t(self->run_cnt_);
                }
                self->ri_ts_ = static_cast<double>(msg.header.stamp.sec) +
                               static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
            }
            if (take_rc != RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
                rcl_reset_error();
            }
            drdds__msg__JointsData__fini(&msg);
        },
        this,
        /*best_effort=*/true);

    ros_impl_->imu_data_sub_id = node_->AddSubscription(
        "/IMU_DATA",
        ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, ImuData),
        10,
        [](void* ud, rcl_subscription_t* sub) {
            auto* self = static_cast<DdsInterface*>(ud);
            drdds__msg__ImuData msg;
            drdds__msg__ImuData__init(&msg);
            rmw_message_info_t msg_info = rmw_get_zero_initialized_message_info();
            rcl_ret_t take_rc = RCL_RET_OK;
            while ((take_rc = rcl_take(sub, &msg, &msg_info, nullptr)) == RCL_RET_OK) {
                self->rpy_ = Vec3f(Deg2Rad(msg.data.roll), Deg2Rad(msg.data.pitch), Deg2Rad(msg.data.yaw));
                self->acc_ << msg.data.acc_x, msg.data.acc_y, msg.data.acc_z;
                self->omega_body_ << msg.data.omega_x, msg.data.omega_y, msg.data.omega_z;
                self->imu_ts_ = static_cast<double>(msg.header.stamp.sec) +
                                static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
            }
            if (take_rc != RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
                rcl_reset_error();
            }
            drdds__msg__ImuData__fini(&msg);
        },
        this,
        /*best_effort=*/true);

    ros_impl_->health_data_sub_id = node_->AddSubscription(
        "/BATTERY_DATA",
        ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, BatteryData),
        10,
        [](void* ud, rcl_subscription_t* sub) {
            auto* self = static_cast<DdsInterface*>(ud);
            drdds__msg__BatteryData msg;
            drdds__msg__BatteryData__init(&msg);
            rmw_message_info_t msg_info = rmw_get_zero_initialized_message_info();
            rcl_ret_t take_rc = RCL_RET_OK;
            while ((take_rc = rcl_take(sub, &msg, &msg_info, nullptr)) == RCL_RET_OK) {
                if (msg.data.size > 0) {
                    self->battery_data_[0] = uint8_t(msg.data.data[0].battery_level);
                    self->remain_bat = self->battery_data_[0] / 100;
                    self->battery_info_[0].battery_level = msg.data.data[0].battery_level;
                }
            }
            if (take_rc != RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
                rcl_reset_error();
            }
            drdds__msg__BatteryData__fini(&msg);
        },
        this,
        /*best_effort=*/true);

    for (int i = 0; i < 50 && s10_ros::ok(); ++i) {
        usleep(20 * 1000);
    }

    control_word[0] = kIndexDisable;
    control_word[1] = kIndexErrorReset;
    control_word[2] = kIndexEnable;
    control_word[3] = kIndexGetStatusWord;
    if (s10_ros::ok()) {
        ResetJointError();
    }
}

DdsInterface::~DdsInterface() {
    if (node_ && ros_impl_) {
        node_->RemoveSubscription(ros_impl_->joint_data_sub_id);
        node_->RemoveSubscription(ros_impl_->imu_data_sub_id);
        node_->RemoveSubscription(ros_impl_->health_data_sub_id);
    }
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
    drdds__msg__JointsDataCmd msg;
    drdds__msg__JointsDataCmd__init(&msg);

    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < dof_num_; ++i) {
            msg.data.joints_data[i].position = 0;
            msg.data.joints_data[i].velocity = 0;
            msg.data.joints_data[i].torque = 0;
            msg.data.joints_data[i].kp = 0;
            msg.data.joints_data[i].kd = 0;
            msg.data.joints_data[i].control_word = control_word[j];
        }
        std::printf("ResetJointError publish!! \n\n");
        std::fflush(stdout);
        node_->Publish(ros_impl_->joint_cmd_pub, &msg);
        usleep(10 * 1000);
    }
    drdds__msg__JointsDataCmd__fini(&msg);
}

void DdsInterface::SetJointCommand(JointCmdMat input) {
    joint_cmd_ = input;
    drdds__msg__JointsDataCmd msg;
    drdds__msg__JointsDataCmd__init(&msg);

    for (int i = 0; i < dof_num_; ++i) {
        msg.data.joints_data[i].position =
                (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        msg.data.joints_data[i].velocity = input(i, 3) * joint_dir_[i];
        msg.data.joints_data[i].torque = input(i, 4) * joint_dir_[i];
        msg.data.joints_data[i].kp = input(i, 0);
        msg.data.joints_data[i].kd = input(i, 2);
        msg.data.joints_data[i].control_word = kIndexMotorControl;
    }
    std::printf("SetJointCommand publish!! \n\n");
    std::fflush(stdout);
    node_->Publish(ros_impl_->joint_cmd_pub, &msg);
    drdds__msg__JointsDataCmd__fini(&msg);
}

VecXf DdsInterface::GetMotorTemperture() { return motor_temperture_; }
VecXf DdsInterface::GetDriverTemperture() { return driver_temperture_; }
double DdsInterface::GetImuTimestamp() { return imu_ts_; }
std::vector<uint16_t> DdsInterface::GetBatteryData() { return battery_data_; }
std::vector<uint16_t> DdsInterface::GetDriverStatusWord() { return driver_status_; }
std::vector<uint16_t> DdsInterface::GetJointDataID() { return joint_data_id_; }
void DdsInterface::RefreshRobotData() {}

void S10Interface::ResetPositionOffset() {
    memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));

    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished() && s10_ros::ok()) {
        ++cnt;
        usleep(1000);

        s10_ros::spin_some(this->get_node());
        current_joint_pos = this->GetJointPosition();
        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i) &&
                !s10_math::is_nan(current_joint_pos(i))) {
                data_updated_[i] = true;
                std::printf("joint %d data updated at %d cnt!\n", i, cnt);
                std::fflush(stdout);
            }
        }
        last_joint_pos = current_joint_pos;

        if (cnt > 10000) {
            for (int i = 0; i < dof_num_; ++i) {
                std::printf("%d :%d\n", i, int(data_updated_[i]));
            }
            std::printf("joint data update is not finished\n");
            std::fflush(stdout);
        }
    }
    for (int i = 1; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -140. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::printf("joint %d offset is changed to %g\n", i, pos_offset_[i]);
        } else if (current_joint_pos(i) > 140. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
            std::printf("joint %d offset is changed to %g\n", i, pos_offset_[i]);
        }
    }
    for (int i = 2; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::printf("joint %d offset is changed to %g\n", i, pos_offset_[i]);
        } else if (current_joint_pos(i) > 164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
            std::printf("joint %d offset is changed to %g\n", i, pos_offset_[i]);
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

S10Interface::S10Interface(const std::string &robot_name) : DdsInterface(robot_name, 16) {
    battery_data_.resize(2 * interface::BATTERY_DATA_SIZE);

    float init_pos_offset[16] =
                        {-35, -145, 156, 0.,
                         35, -145, 156, 0,
                         -35, 145, -156, 0,
                         35, 145, -156, 0};
    float joint_dir[16] = {1, 1, -1, 1,
                           1, -1, 1, -1,
                           -1, 1, -1, 1.,
                           -1, -1, 1, -1};
    for (int i = 0; i < dof_num_; ++i) {
        pos_offset_[i] = init_pos_offset[i];
        joint_dir_[i] = joint_dir[i];
        data_updated_[i] = false;
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

S10Interface::~S10Interface() = default;

void S10Interface::Start() {
    time_stamp_ = GetTimestampMs();
    ResetPositionOffset();
}

void S10Interface::Stop() {}

void S10Interface::SetJointCommand(JointCmdMat input) {
    drdds__msg__JointsDataCmd msg;
    drdds__msg__JointsDataCmd__init(&msg);
    for (int i = 0; i < dof_num_; ++i) {
        msg.data.joints_data[i].position =
                (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        msg.data.joints_data[i].velocity = input(i, 3) * joint_dir_[i];
        msg.data.joints_data[i].torque = input(i, 4) * joint_dir_[i];
        msg.data.joints_data[i].kp = input(i, 0);
        if (i % 4 == 3) {
            msg.data.joints_data[i].kp = 0;
        }
        msg.data.joints_data[i].kd = input(i, 2);
        msg.data.joints_data[i].control_word = kIndexMotorControl;
    }
    node_->Publish(ros_impl_->joint_cmd_pub, &msg);
    drdds__msg__JointsDataCmd__fini(&msg);
}
