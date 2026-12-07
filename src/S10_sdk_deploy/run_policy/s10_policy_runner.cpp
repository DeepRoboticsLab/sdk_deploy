#include "s10_policy_factory.hpp"
#include "s10_policy_runner.hpp"

std::shared_ptr<PolicyRunnerBase> CreateS10PolicyRunner(const std::string& policy_name,
                                                        const std::string& policy_path) {
    return std::make_shared<S10PolicyRunner>(policy_name, policy_path);
}
