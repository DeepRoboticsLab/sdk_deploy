/**
 * @file pd_config_loader.cpp
 * @brief Implementation of runtime PD gain loading (see pd_config_loader.hpp).
 *
 * nlohmann/json is included only in this translation unit so that the heavy
 * header does not slow down compilation of the rest of the SDK.
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 */

#include "pd_config_loader.hpp"

#include <fstream>
#include <iostream>
#include <vector>

#include "json.hpp"

void LoadPdGainsFromConfig(const std::string &policy_path, types::VecXf &kp, types::VecXf &kd) {
    std::string cfg_path = "s10_pd_config.json";
    const auto slash = policy_path.find_last_of('/');
    if (slash != std::string::npos) {
        cfg_path = policy_path.substr(0, slash + 1) + cfg_path;
    }

    std::ifstream ifs(cfg_path);
    if (!ifs.good()) {
        return;  // No config file: keep built-in defaults (original hardcoded values).
    }

    try {
        const nlohmann::json j = nlohmann::json::parse(ifs);
        if (j.contains("kp")) {
            const auto v = j["kp"].get<std::vector<float>>();
            if (v.size() == static_cast<size_t>(kp.size())) {
                kp = Eigen::Map<const types::VecXf>(v.data(), v.size());
            } else {
                std::cerr << "PD config: kp size " << v.size() << " != " << kp.size()
                          << ", keeping defaults" << std::endl;
            }
        }
        if (j.contains("kd")) {
            const auto v = j["kd"].get<std::vector<float>>();
            if (v.size() == static_cast<size_t>(kd.size())) {
                kd = Eigen::Map<const types::VecXf>(v.data(), v.size());
            } else {
                std::cerr << "PD config: kd size " << v.size() << " != " << kd.size()
                          << ", keeping defaults" << std::endl;
            }
        }
        std::cout << "PD gains loaded from " << cfg_path << std::endl;
    } catch (const std::exception &e) {
        std::cerr << "PD config " << cfg_path << " ignored: " << e.what() << std::endl;
    }
}
