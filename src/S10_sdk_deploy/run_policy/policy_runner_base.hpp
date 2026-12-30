#pragma once

#include "common_types.h"
#include "basic_function.hpp"
#include <string>

using namespace types;

class PolicyRunnerBase {
public:
    explicit PolicyRunnerBase(std::string policy_name) : policy_name_(std::move(policy_name)) {
        vel_delta_const_ << 0.3f, 0.2f, 0.3f;
        cmd_vel_input_.setZero();
    }
    virtual ~PolicyRunnerBase() = default;

    virtual void DisplayPolicyInfo() {}
    virtual RobotAction getRobotAction(const RobotBasicState&, const UserCommand&) = 0;
    virtual void OnEnter() = 0;
    virtual void SetDecimation(int d) { decimation_ = d; }

    const std::string policy_name_;
    int decimation_{0};
    int run_cnt_{0};
    Vec3f vel_delta_const_, cmd_vel_input_;
};
