#pragma once

#include "state_base.h"
#include "policy_runner_base.hpp"
#include "robot_interface.h"
#include "user_command_interface.h"
#include "basic_function.hpp"
#include <atomic>
#include <memory>
#include <thread>

class S10PolicyRunner;

namespace qw {
class RLControlState : public StateBase {
private:
    RobotBasicState rbs_[2];
    std::atomic<int> rbs_write_index_{0};
    int getrbsReadIndex() const { return 1 - rbs_write_index_.load(std::memory_order_acquire); }

    int state_run_cnt_{-1};

    std::shared_ptr<PolicyRunnerBase> policy_ptr_;
    std::shared_ptr<S10PolicyRunner> s10_policy_;

    std::thread run_policy_thread_;
    bool start_flag_ = true;

    float policy_cost_time_ = 1.f;

    Eigen::MatrixXf acc_rot = Eigen::MatrixXf::Zero(20, 3);
    int acc_rot_count = 0;

    void UpdateRobotObservation();
    void PolicyRunner();

public:
    RLControlState(const RobotName& robot_name, const std::string& state_name,
                   std::shared_ptr<ControllerData> data_ptr);
    ~RLControlState() override;

    void OnEnter() override;
    void OnExit() override;
    void Run() override;
    bool LoseControlJudge() override;
    bool PostureUnsafeCheck();
    StateName GetNextStateName() override;
};
}  // namespace qw
