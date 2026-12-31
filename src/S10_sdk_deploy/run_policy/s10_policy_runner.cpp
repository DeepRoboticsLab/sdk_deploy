#include "s10_policy_runner.hpp"

std::shared_ptr<PolicyRunnerBase> MakeS10Policy(const std::string& path) {
    return std::make_shared<S10PolicyRunner>("s10_policy", path);
}
