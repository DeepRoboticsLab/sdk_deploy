/**
 * @file s10_policy_runner.hpp
 * @brief s10_policy_runner (Pimpl header decoupled from ONNX Runtime & kp/kd definitions)
 * @author Bo (Percy) Peng
 * @version 1.1
 * @date 2025-11-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 */

#pragma once

#include "policy_runner_base.hpp"

#include <memory>
#include <string>
#include <vector>

class S10PolicyRunner : public PolicyRunnerBase {
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

public:
    S10PolicyRunner(const std::string& policy_name, const std::string& policy_path);
    ~S10PolicyRunner() override;

    S10PolicyRunner(const S10PolicyRunner&) = delete;
    S10PolicyRunner& operator=(const S10PolicyRunner&) = delete;
    S10PolicyRunner(S10PolicyRunner&&) noexcept;
    S10PolicyRunner& operator=(S10PolicyRunner&&) noexcept;

    std::vector<int> generate_permutation(
        const std::vector<std::string>& from,
        const std::vector<std::string>& to,
        int default_index = 0);

    void DisplayPolicyInfo() override;
    void OnEnter() override;
    VecXf Onnx_infer(VecXf current_observation);
    RobotAction getRobotAction(const RobotBasicState& ro, const UserCommand& uc) override;
    void setDefaultJointPos(const VecXf& pos);
    double getCurrentTime();
};
