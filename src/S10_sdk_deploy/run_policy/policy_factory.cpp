#include "policy_factory.h"
#include "s10_policy_runner.hpp"

std::shared_ptr<PolicyRunnerBase> CreateS10Policy(
    const std::string& name, const std::string& path) {
    return std::shared_ptr<PolicyRunnerBase>(new S10PolicyRunner(name, path));
}
#include "s10_vector_log.h"
#include <ostream>

namespace s10_log {
std::ostream &operator<<(std::ostream &stream, VectorView value) {
    return stream << Eigen::Map<const types::VecXf>(value.data, value.size).transpose();
}
}
