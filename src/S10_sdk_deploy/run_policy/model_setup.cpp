#include "model_setup.hpp"

#include <filesystem>
#include <unordered_map>

namespace s10 {
std::string ModelPath(const char* controller_file) {
    namespace fs = std::filesystem;
    const auto base = fs::path(controller_file).parent_path();
    return fs::canonical(base / ".." / ".." / "policy" / "policy.onnx").string();
}

std::vector<int> JointPermutation(const std::vector<std::string>& from,
                                  const std::vector<std::string>& to, int default_index) {
    std::unordered_map<std::string, int> idx_map;
    for (int i = 0; i < from.size(); ++i) {
        idx_map[from[i]] = i;
    }

    std::vector<int> perm;
    for (const auto& name : to) {
        auto it = idx_map.find(name);
        if (it != idx_map.end()) {
            perm.push_back(it->second);
        } else {
            perm.push_back(default_index);  // 如果找不到，就填默认值
        }
    }

    return perm;
}
}  // namespace s10
