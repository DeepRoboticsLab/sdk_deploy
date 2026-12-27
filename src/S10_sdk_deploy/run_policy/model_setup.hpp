#pragma once

#include <string>
#include <vector>

namespace s10 {
std::string ModelPath(const char* controller_file);
std::vector<int> JointPermutation(const std::vector<std::string>& from,
                                  const std::vector<std::string>& to, int default_index);
}  // namespace s10
