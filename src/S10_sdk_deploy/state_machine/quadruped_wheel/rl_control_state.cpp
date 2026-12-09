#include "rl_control_state.hpp"

#include "policy_runner_base.hpp"
#include "s10_policy_runner.hpp"
#include "robot_interface.h"
#include "user_command_interface.h"
#include "basic_function.hpp"

#include <chrono>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <time.h>

namespace qw {

int RLControlState::getrbsReadIndex() const {
    return 1 - rbs_write_index_.load(std::memory_order_acquire);
}

void RLControlState::UpdateRobotObservation() {
    int write_idx = rbs_write_index_.load(std::memory_order_relaxed);
    RobotBasicState& buffer = rbs_[write_idx];

    buffer.base_rpy = ri_ptr_->GetImuRpy();
    buffer.base_rot_mat = RpyToRm(buffer.base_rpy);
    buffer.base_omega = ri_ptr_->GetImuOmega();
    buffer.base_acc = ri_ptr_->GetImuAcc();
    buffer.joint_pos = ri_ptr_->GetJointPosition();
    buffer.joint_vel = ri_ptr_->GetJointVelocity();
    buffer.joint_tau = ri_ptr_->GetJointTorque();

    // 储存
    buffer.flt_base_acc_mat.row(acc_rot_count) = buffer.base_acc.transpose();
    acc_rot_count += 1;
    acc_rot_count = acc_rot_count % 20;

    rbs_write_index_.store(1 - write_idx,  std::memory_order_release);
}

void RLControlState::PolicyRunner() {
    int run_cnt_record = -1;
    while (start_flag_) {
        if (state_run_cnt_ % policy_ptr_->decimation_ == 0 && state_run_cnt_ != run_cnt_record) {
            timespec start_timestamp, end_timestamp;
            clock_gettime(CLOCK_MONOTONIC, &start_timestamp);
            auto ra = policy_ptr_->getRobotAction(rbs_[getrbsReadIndex()], *(uc_ptr_->GetUserCommand()));

            MatXf res = ra.ConvertToMat();

            ri_ptr_->SetJointCommand(res);
            run_cnt_record = state_run_cnt_;
            clock_gettime(CLOCK_MONOTONIC, &end_timestamp);
            policy_cost_time_ = (end_timestamp.tv_sec - start_timestamp.tv_sec) * 1e3
                                + (end_timestamp.tv_nsec - start_timestamp.tv_nsec) / 1e6;

        }
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
}

RLControlState::RLControlState(const RobotName &robot_name, const std::string &state_name,
                               std::shared_ptr<ControllerData> data_ptr)
    : StateBase(robot_name, state_name, data_ptr) {
    if (robot_name_ == RobotName::S10) {
        const std::string source_file = __FILE__;
        const auto slash = source_file.find_last_of('/');
        const std::string raw = (slash == std::string::npos ? "." : source_file.substr(0, slash))
                                + "/../../policy/policy.onnx";
        char resolved[PATH_MAX];
        if (::realpath(raw.c_str(), resolved) == nullptr) {
            throw std::runtime_error("Failed to resolve policy.onnx path: " + raw);
        }
        s10_policy_ = std::make_shared<S10PolicyRunner>("s10_policy", resolved);
    }

    policy_ptr_ = s10_policy_;
    if (!policy_ptr_) {
        std::fflush(stdout);
        std::fprintf(stderr, "error policy\n");
        std::fflush(stderr);
        std::exit(0);
    }
    policy_ptr_->DisplayPolicyInfo();
}

RLControlState::~RLControlState() = default;

void RLControlState::OnEnter() {
    state_run_cnt_ = -1;
    start_flag_ = true;
    run_policy_thread_ = std::thread(&RLControlState::PolicyRunner, this);
    policy_ptr_->OnEnter();
    StateBase::msfb_.UpdateCurrentState(RobotMotionState::RLControlMode);
}

void RLControlState::OnExit() {
    start_flag_ = false;
    run_policy_thread_.join();
    state_run_cnt_ = -1;
}

void RLControlState::Run() {
    UpdateRobotObservation();
    state_run_cnt_++;
}

bool RLControlState::LoseControlJudge() {
    if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) return true;
    return PostureUnsafeCheck();
}

bool RLControlState::PostureUnsafeCheck() {
    // Vec3f rpy = ri_ptr_->GetImuRpy();
    // if(rpy(0) > 30./180*M_PI || rpy(1) > 45./180*M_PI){
    //     const auto deg = 180./M_PI*rpy;
    //     std::printf("posture value: %g %g %g\n", deg(0), deg(1), deg(2));
    //     std::fflush(stdout);
    //     return true;
    // }
    return false;
}

StateName RLControlState::GetNextStateName() {
    if (uc_ptr_->GetUserCommand()->safe_control_mode != 0)
        return StateName::kJointDamping;
    if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::LieDown))
        return StateName::kLieDown;

    return StateName::kRLControl;
}

} // namespace qw
