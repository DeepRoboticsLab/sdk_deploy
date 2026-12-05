#pragma once
#include <memory>
#include <string>

class PolicyRunnerBase;
std::shared_ptr<PolicyRunnerBase> CreateS10Policy(
    const std::string& name, const std::string& path);
