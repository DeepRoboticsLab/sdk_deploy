#include "s10_interface.hpp"
#include "basic_function.hpp"

#include "drdds/msg/joints_data_cmd.h"
#include "rosidl_runtime_c/message_type_support_struct.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <unistd.h>

void S10Interface::ResetPositionOffset() {
    memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));

    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished()) {
        ++cnt;
        usleep(1000);

        node_->SpinSome();
        current_joint_pos = this->GetJointPosition();
        for (int i = 0; i < dof_num_; ++i) {
            if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i) &&
                !std::isnan(current_joint_pos(i))) {
                data_updated_[i] = true;
                std::printf("joint %d data updated at %d cnt!\n", i, cnt);
                std::fflush(stdout);
            }
        }
        last_joint_pos = current_joint_pos;

        if (cnt > 10000) {
            for (int i = 0; i < dof_num_; ++i) {
                std::printf("%d :%d\n", i, static_cast<int>(data_updated_[i]));
                std::fflush(stdout);
            }
            std::fputs("joint data update is not finished\n", stdout);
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

    float init_pos_offset[16] = {
        -35, -145, 156, 0.,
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

void S10Interface::SetJointCommand(MatXf input) {
    drdds__msg__JointsDataCmd msg{};
    if (!drdds__msg__JointsDataCmd__init(&msg)) return;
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
    node_->Publish(joint_cmd_pub_, &msg);
    drdds__msg__JointsDataCmd__fini(&msg);
}
