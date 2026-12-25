#include "hardware/s10_interface.hpp"
#include "basic_function.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <unistd.h>

void S10Interface::ResetPositionOffset() {
    std::memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));

    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished()) {
        ++cnt;
        usleep(1000);

        SpinSomeNode();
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
            for (int i = 0; i < dof_num_; ++i) {
                std::cout << i << " :" << data_updated_[i] << std::endl;
            }
            std::cout << "joint data update is not finished\n";
        }
    }
    for (int i = 1; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -140. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.f;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 140. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.f;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 2; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.f;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.f;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 0; i < dof_num_; ++i) {
        joint_config_[i].dir = joint_dir_[i];
        joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
    }
}

S10Interface::S10Interface(const std::string& robot_name) : DdsInterface(robot_name, 16) {
    battery_data_.resize(2 * interface::BATTERY_DATA_SIZE);

    float init_pos_offset[16] = {
        -35, -145, 156, 0.f,
         35, -145, 156, 0.f,
        -35,  145, -156, 0.f,
         35,  145, -156, 0.f
    };
    float joint_dir[16] = {
         1,  1, -1,  1,
         1, -1,  1, -1,
        -1,  1, -1,  1.f,
        -1, -1,  1, -1
    };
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

void S10Interface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    PublishJointCommand(input, true, false);
}
