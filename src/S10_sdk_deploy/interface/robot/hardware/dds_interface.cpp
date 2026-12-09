#include "dds_interface.hpp"
#include "basic_function.hpp"

#include "drdds/msg/joints_data.h"
#include "drdds/msg/joints_data_cmd.h"
#include "drdds/msg/imu_data.h"
#include "drdds/msg/battery_data.h"
#include "builtin_interfaces/msg/time.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

namespace {
RclNode::Qos ResolveSensorSubscriptionQos() {
    const char* env = std::getenv("S10_DDS_QOS");
    if (!env || env[0] == '\0') return RclNode::Qos::Default;
    if (std::strcmp(env, "best_effort") == 0) {
        std::fputs("[DdsInterface] S10_DDS_QOS=best_effort: using SensorData (BEST_EFFORT) QoS for sensor subscriptions\n", stdout);
        std::fflush(stdout);
        return RclNode::Qos::SensorData;
    }
    std::fprintf(stderr, "[DdsInterface] Warning: unsupported S10_DDS_QOS='%s', falling back to Default (RELIABLE)\n", env);
    std::fflush(stderr);
    return RclNode::Qos::Default;
}
}  // namespace

DdsInterface::DdsInterface(const std::string &robot_name, const int &dof_num)
    : interface::RobotInterface(robot_name, dof_num) {
    std::printf("%s is using Ecan Hardware Interface\n", robot_name.c_str());
    std::fflush(stdout);
    joint_pos_ = VecXf::Zero(dof_num_);
    joint_vel_ = VecXf::Zero(dof_num_);
    joint_tau_ = VecXf::Zero(dof_num_);
    motor_temperture_ = VecXf::Zero(dof_num_);
    driver_temperture_ = VecXf::Zero(dof_num_);

    pos_offset_ = new float[dof_num_]();
    joint_dir_ = new float[dof_num_]();
    data_updated_ = new bool[dof_num_]();
    joint_config_ = new JointConfig[dof_num_]();
    control_word = new uint16_t[4];

    driver_status_.resize(dof_num_);
    joint_data_id_.resize(dof_num_);
    battery_data_.resize(interface::BATTERY_DATA_SIZE);

    const RclNode::Qos sensor_qos = ResolveSensorSubscriptionQos();
    joint_cmd_pub_ = node_->CreatePublisher(
        "/JOINTS_CMD", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsDataCmd),
        RclNode::Qos::Default, 10);
    joint_data_sub_ = node_->CreateSubscription(
        "/JOINTS_DATA", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, JointsData),
        [](const void* message, void* user_data) {
            static_cast<DdsInterface*>(user_data)->Handler(
                static_cast<const drdds__msg__JointsData*>(message));
        }, this, sizeof(drdds__msg__JointsData),
        [](void* m) -> bool { return drdds__msg__JointsData__init(static_cast<drdds__msg__JointsData*>(m)); },
        [](void* message) { drdds__msg__JointsData__fini(static_cast<drdds__msg__JointsData*>(message)); },
        sensor_qos, 10);
    imu_data_sub_ = node_->CreateSubscription(
        "/IMU_DATA", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, ImuData),
        [](const void* message, void* user_data) {
            static_cast<DdsInterface*>(user_data)->HandlerIMU(
                static_cast<const drdds__msg__ImuData*>(message));
        }, this, sizeof(drdds__msg__ImuData),
        [](void* m) -> bool { return drdds__msg__ImuData__init(static_cast<drdds__msg__ImuData*>(m)); },
        [](void* message) { drdds__msg__ImuData__fini(static_cast<drdds__msg__ImuData*>(message)); },
        sensor_qos, 10);
    health_data_sub_ = node_->CreateSubscription(
        "/BATTERY_DATA", ROSIDL_GET_MSG_TYPE_SUPPORT(drdds, msg, BatteryData),
        [](const void* message, void* user_data) {
            static_cast<DdsInterface*>(user_data)->HandlerHealth(
                static_cast<const drdds__msg__BatteryData*>(message));
        }, this, sizeof(drdds__msg__BatteryData),
        [](void* m) -> bool { return drdds__msg__BatteryData__init(static_cast<drdds__msg__BatteryData*>(m)); },
        [](void* message) { drdds__msg__BatteryData__fini(static_cast<drdds__msg__BatteryData*>(message)); },
        sensor_qos, 10);

    usleep(1000 * 1000);

    control_word[0] = kIndexDisable;
    control_word[1] = kIndexErrorReset;
    control_word[2] = kIndexEnable;
    control_word[3] = kIndexGetStatusWord;
    ResetJointError();
}

DdsInterface::~DdsInterface() {
    joint_data_sub_ = {};
    imu_data_sub_ = {};
    health_data_sub_ = {};
    joint_cmd_pub_ = {};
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
    while (!IsDataUpdatedFinished()) {
        ++cnt;
        this->RefreshRobotData();
        node_->SpinSome();
        current_joint_pos = this->GetJointPosition();

        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i)) {
                data_updated_[i] = true;
            }
        }
        last_joint_pos = current_joint_pos;
        usleep(1000);
        if (cnt == 10000) {
            std::printf("%p\n", static_cast<void*>(data_updated_));
            std::fputs("joint data update is not finished\n", stdout);
            std::fflush(stdout);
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

void DdsInterface::ResetJointError() {
    drdds__msg__JointsDataCmd msg{};
    if (!drdds__msg__JointsDataCmd__init(&msg)) return;

    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < dof_num_; ++i) {
            msg.data.joints_data[i].position = 0;
            msg.data.joints_data[i].velocity = 0;
            msg.data.joints_data[i].torque = 0;
            msg.data.joints_data[i].kp = 0;
            msg.data.joints_data[i].kd = 0;
            msg.data.joints_data[i].control_word = control_word[j];
        }
        std::fputs("ResetJointError publish!! \n\n", stdout);
        std::fflush(stdout);
        node_->Publish(joint_cmd_pub_, &msg);
        usleep(10 * 1000);
    }
    drdds__msg__JointsDataCmd__fini(&msg);
}

void DdsInterface::SetJointCommand(MatXf input) {
    joint_cmd_ = input;
    drdds__msg__JointsDataCmd msg{};
    if (!drdds__msg__JointsDataCmd__init(&msg)) return;

    for (int i = 0; i < dof_num_; ++i) {
        msg.data.joints_data[i].position =
            (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        msg.data.joints_data[i].velocity = input(i, 3) * joint_dir_[i];
        msg.data.joints_data[i].torque = input(i, 4) * joint_dir_[i];
        msg.data.joints_data[i].kp = input(i, 0);
        msg.data.joints_data[i].kd = input(i, 2);
        msg.data.joints_data[i].control_word = kIndexMotorControl;
    }
    std::fputs("SetJointCommand publish!! \n\n", stdout);
    std::fflush(stdout);
    node_->Publish(joint_cmd_pub_, &msg);
    drdds__msg__JointsDataCmd__fini(&msg);
}

VecXf DdsInterface::GetMotorTemperture() { return motor_temperture_; }
VecXf DdsInterface::GetDriverTemperture() { return driver_temperture_; }
double DdsInterface::GetImuTimestamp() { return imu_ts_; }
std::vector<uint16_t> DdsInterface::GetBatteryData() { return battery_data_; }
std::vector<uint16_t> DdsInterface::GetDriverStatusWord() { return driver_status_; }
std::vector<uint16_t> DdsInterface::GetJointDataID() { return joint_data_id_; }
void DdsInterface::RefreshRobotData() {}

void DdsInterface::Handler(const drdds__msg__JointsData* msg) {
    ++run_cnt_;
    for (int i = 0; i < dof_num_; ++i) {
        joint_pos_(i) = msg->data.joints_data[i].position * joint_dir_[i] + pos_offset_[i] / 180. * M_PI;
        joint_vel_(i) = msg->data.joints_data[i].velocity * joint_dir_[i];
        joint_tau_(i) = msg->data.joints_data[i].torque * joint_dir_[i];
        motor_temperture_(i) = float(msg->data.joints_data[i].motion_temp);
        driver_temperture_(i) = float(msg->data.joints_data[i].driver_temp);
        driver_status_[i] = msg->data.joints_data[i].status_word;
        joint_data_id_[i] = uint16_t(run_cnt_);
    }
    ri_ts_ = double(msg->header.stamp.sec) + double(msg->header.stamp.nanosec) * 1e-9;
}

void DdsInterface::HandlerIMU(const drdds__msg__ImuData* msg) {
    rpy_ = Vec3f(Deg2Rad(msg->data.roll), Deg2Rad(msg->data.pitch), Deg2Rad(msg->data.yaw));
    acc_ << msg->data.acc_x, msg->data.acc_y, msg->data.acc_z;
    omega_body_ << msg->data.omega_x, msg->data.omega_y, msg->data.omega_z;
    imu_ts_ = double(msg->header.stamp.sec) + double(msg->header.stamp.nanosec) * 1e-9;
}

void DdsInterface::HandlerHealth(const drdds__msg__BatteryData* msg) {
    if (msg->data.size == 0) return;
    battery_data_[0] = uint8_t(msg->data.data[0].battery_level);
    remain_bat = battery_data_[0] / 100;
    battery_info_[0].battery_level = msg->data.data[0].battery_level;
}
