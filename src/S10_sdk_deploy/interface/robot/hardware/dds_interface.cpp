#include "hardware/s10_interface.hpp"
#include "basic_function.hpp"
#include "dds_command_interface.hpp"
#include "state_machine_base.h"

#include "motion_state_feedback.hpp"

namespace interface {

RobotInterface::RobotInterface(const std::string& robot_name, int dof_num)
    : robot_name_(robot_name), dof_num_(dof_num) {
    start_flag_ = true;
    joint_cmd_ = Eigen::Matrix<float, Eigen::Dynamic, 5>::Zero(dof_num_, 5);
    node_ = s10_ros2::CreateNode("rl_deploy");
}

RobotInterface::~RobotInterface() = default;

}  // namespace interface

void StateMachineBase::Run() {
    run_thread_ = std::thread(&StateMachineBase::RunThread, this);
    s10_ros2::SpinNode(ri_ptr_->get_node());

    if (run_thread_.joinable())
        run_thread_.join();
}

void StateMachineBase::RunThread() {
    set_timer.time_init(5);
    startTime = set_timer.get_start_time();

    while (s10_ros2::IsRosOk()) {
        if (set_timer.time_interrupt()) {
            ri_ptr_->RefreshRobotData();

            current_controller_->Run();

            if (current_controller_->LoseControlJudge()) {
                next_state_name_ = StateName::kJointDamping;
            } else {
                next_state_name_ = current_controller_->GetNextStateName();
            }

            if (next_state_name_ != current_state_name_) {
                current_controller_->OnExit();
                std::cout << current_controller_->state_name_ << " ------------> ";
                current_controller_ = GetStateControllerPtr(next_state_name_);
                std::cout << current_controller_->state_name_ << std::endl;
                current_controller_->OnEnter();
                current_state_name_ = next_state_name_;
            }
            ++run_cnt_;
        }
    }
}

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
        s10_ros2::SpinSomeNode(this->get_node());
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
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 90. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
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

    joint_cmd_pub_ = s10_ros2::CreateJointsCmdPublisher(node_);
    joint_data_sub_ = s10_ros2::CreateJointsDataSubscription(
        node_, dof_num_, [this](const s10_ros2::JointsDataSample& s) { this->OnJointsData(s); });
    imu_data_sub_ = s10_ros2::CreateImuDataSubscription(
        node_, [this](const s10_ros2::ImuDataSample& s) { this->OnImuData(s); });
    health_data_sub_ = s10_ros2::CreateBatteryDataSubscription(
        node_, [this](const s10_ros2::BatteryDataSample& s) { this->OnBatteryData(s); });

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
VecXf DdsInterface::GetMotorTemperture() { return motor_temperture_; }
VecXf DdsInterface::GetDriverTemperture() { return driver_temperture_; }
double DdsInterface::GetImuTimestamp() { return imu_ts_; }
std::vector<uint16_t> DdsInterface::GetBatteryData() { return battery_data_; }
std::vector<uint16_t> DdsInterface::GetDriverStatusWord() { return driver_status_; }
std::vector<uint16_t> DdsInterface::GetJointDataID() { return joint_data_id_; }
void DdsInterface::RefreshRobotData() {}

void DdsInterface::ResetJointError() {
    s10_ros2::JointCmdItem items[32]{};
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < dof_num_; ++i) {
            items[i] = s10_ros2::JointCmdItem{0, 0, 0, 0, 0, control_word[j]};
        }
        std::cout << "ResetJointError publish!! \n" << std::endl;
        s10_ros2::PublishJointsCmd(joint_cmd_pub_, items, dof_num_);
        usleep(10 * 1000);
    }
}

void DdsInterface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    joint_cmd_ = input;
    s10_ros2::JointCmdItem items[32]{};
    for (int i = 0; i < dof_num_; ++i) {
        items[i].position = (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        items[i].velocity = input(i, 3) * joint_dir_[i];
        items[i].torque = input(i, 4) * joint_dir_[i];
        items[i].kp = input(i, 0);
        items[i].kd = input(i, 2);
        items[i].control_word = kIndexMotorControl;
    }
    std::cout << "SetJointCommand publish!! \n" << std::endl;
    s10_ros2::PublishJointsCmd(joint_cmd_pub_, items, dof_num_);
}

void DdsInterface::OnJointsData(const s10_ros2::JointsDataSample& sample) {
    ++run_cnt_;
    for (int i = 0; i < dof_num_; ++i) {
        joint_pos_(i) = sample.position[i] * joint_dir_[i] + pos_offset_[i] / 180. * M_PI;
        joint_vel_(i) = sample.velocity[i] * joint_dir_[i];
        joint_tau_(i) = sample.torque[i] * joint_dir_[i];
        motor_temperture_(i) = sample.motion_temp[i];
        driver_temperture_(i) = sample.driver_temp[i];
        driver_status_[i] = sample.status_word[i];
        joint_data_id_[i] = uint16_t(run_cnt_);
    }
    ri_ts_ = sample.stamp_sec;
}

void DdsInterface::OnImuData(const s10_ros2::ImuDataSample& sample) {
    rpy_ << sample.roll, sample.pitch, sample.yaw;
    acc_ << sample.acc_x, sample.acc_y, sample.acc_z;
    omega_body_ << sample.omega_x, sample.omega_y, sample.omega_z;
    imu_ts_ = sample.stamp_sec;
}

void DdsInterface::OnBatteryData(const s10_ros2::BatteryDataSample& sample) {
    battery_data_[0] = sample.battery_level;
    remain_bat = battery_data_[0] / 100;
    battery_info_[0].battery_level = sample.battery_level;
}

void S10Interface::ResetPositionOffset() {
    memset(data_updated_, 0, dof_num_ * sizeof(bool));
    this->SetJointCommand(MatXf::Zero(dof_num_, 5));

    VecXf last_joint_pos = this->GetJointPosition();
    VecXf current_joint_pos = this->GetJointPosition();
    int cnt = 0;
    while (!IsDataUpdatedFinished()) {
        ++cnt;
        usleep(1000);

        s10_ros2::SpinSomeNode(this->get_node());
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
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 140. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        }
    }
    for (int i = 2; i < dof_num_; i += 4) {
        if (current_joint_pos(i) < -164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] + 360.;
            std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
        } else if (current_joint_pos(i) > 164. / 180. * M_PI) {
            pos_offset_[i] = pos_offset_[i] - 360.;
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

    float init_pos_offset[16] =
        {-35, -145, 156, 0.,
          35, -145, 156, 0,
         -35,  145, -156, 0,
          35,  145, -156, 0};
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

void S10Interface::SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
    s10_ros2::JointCmdItem items[32]{};
    for (int i = 0; i < dof_num_; ++i) {
        items[i].position = (input(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
        items[i].velocity = input(i, 3) * joint_dir_[i];
        items[i].torque = input(i, 4) * joint_dir_[i];
        items[i].kp = (i % 4 == 3) ? 0.0f : input(i, 0);
        items[i].kd = input(i, 2);
        items[i].control_word = kIndexMotorControl;
    }
    s10_ros2::PublishJointsCmd(joint_cmd_pub_, items, dof_num_);
}

std::unordered_map<std::string, KeyCode> DdsCommandInterface::keyMap = {
    {"G20_KEY_L1", KeyCode::L1},
    {"G20_KEY_L2", KeyCode::L2},
    {"G20_KEY_R1", KeyCode::R1},
    {"G20_KEY_R2", KeyCode::R2},
    {"G12_KEY_C", KeyCode::L1},
    {"G12_KEY_A", KeyCode::L2},
    {"G12_KEY_B", KeyCode::R1},
    {"G12_KEY_D", KeyCode::R2}};

DdsCommandInterface::DdsCommandInterface(RobotName robot_name) : UserCommandInterface(robot_name) {
    std::memset(usr_cmd_, 0, sizeof(UserCommand));
}

DdsCommandInterface::~DdsCommandInterface() {
    Stop();
}

void DdsCommandInterface::SetNode(std::shared_ptr<rclcpp::Node> node) {
    node_ = std::move(node);
}

void DdsCommandInterface::Start() {
    if (!node_) {
        std::cerr << "[DDS] Error: node not set! Call SetNode() first." << std::endl;
        return;
    }
    steer_sub_ = s10_ros2::CreateSteerSubscription(
        node_, [this](const s10_ros2::SteerSample& s) { this->OnSteer(s); });
    key_sub_ = s10_ros2::CreateKeySubscription(
        node_, [this](const std::string& k) { this->OnKey(k); });

    std::cout << "\n╔════════════════════════════════════════════════╗\n"
              << "║              DDS COMMAND INTERFACE              ║\n"
              << "╚════════════════════════════════════════════════╝\n"
              << "  Topics:\n"
              << "    /STEER      → x=Forward, y=Side, yaw=Yaw\n"
              << "    /GAMEPAD_KEY → key name string\n"
              << "  Keys: L1=Stand  L2=RL Ctrl  R1=Lie Down  R2=Damping\n"
              << "\n";
}

void DdsCommandInterface::Stop() {
    if (steer_sub_) steer_sub_.reset();
    if (key_sub_) key_sub_.reset();
    usr_cmd_->forward_vel_scale = 0.0f;
    usr_cmd_->side_vel_scale = 0.0f;
    usr_cmd_->turnning_vel_scale = 0.0f;
}

UserCommand* DdsCommandInterface::GetUserCommand() {
    return usr_cmd_;
}

void DdsCommandInterface::OnSteer(const s10_ros2::SteerSample& sample) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    usr_cmd_->forward_vel_scale = sample.x;
    usr_cmd_->side_vel_scale = sample.y;
    usr_cmd_->turnning_vel_scale = sample.yaw;

    static auto last_print = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_print).count() >= 0.5) {
        last_print = now;
        std::cout << "[DDS] Steer X=" << usr_cmd_->forward_vel_scale
                  << " Y=" << usr_cmd_->side_vel_scale
                  << " Yaw=" << usr_cmd_->turnning_vel_scale << std::endl;
    }
}

void DdsCommandInterface::OnKey(const std::string& keyStr) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    std::cout << "[DDS] Key: " << keyStr << std::endl;
    if (keyMap.count(keyStr)) {
        KeyCode code = keyMap[keyStr];
        switch (code) {
            case KeyCode::L1:
                if (msfb_->GetCurrentState() == RobotMotionState::WaitingForStand
                    || msfb_->GetCurrentState() == RobotMotionState::LieDown) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                    std::cout << "[DDS][MODE] Standing Up" << std::endl;
                }
                break;
            case KeyCode::L2:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::RLControlMode);
                    std::cout << "[DDS][MODE] RL Control" << std::endl;
                }
                break;
            case KeyCode::R1:
                if (msfb_->GetCurrentState() == RobotMotionState::StandingUp
                    || msfb_->GetCurrentState() == RobotMotionState::RLControlMode) {
                    usr_cmd_->target_mode = uint8_t(RobotMotionState::LieDown);
                    std::cout << "[DDS][MODE] Lie Down" << std::endl;
                }
                break;
            case KeyCode::R2:
                usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                std::cout << "[DDS][MODE] Joint Damping" << std::endl;
                break;
            default:
                break;
        }
    }
}
