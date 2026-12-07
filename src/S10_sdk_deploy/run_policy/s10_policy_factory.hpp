#pragma once

#include "policy_runner_base.hpp"
#include <memory>
#include <string>

std::shared_ptr<PolicyRunnerBase> CreateS10PolicyRunner(const std::string& policy_name,
                                                        const std::string& policy_path);
