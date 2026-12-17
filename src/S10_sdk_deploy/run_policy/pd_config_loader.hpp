/**
 * @file pd_config_loader.hpp
 * @brief Runtime loading of PD gains (kp/kd) from an optional JSON config.
 *
 * Root-cause fix: kp/kd were hardcoded inside s10_policy_runner.hpp, so every
 * gain retune forced a full recompilation of the whole SDK. Gains are control
 * parameters, not build-time constants. This loader reads an optional
 * `s10_pd_config.json` located next to the policy model file. When the file
 * is absent or malformed, the built-in defaults (identical to the previous
 * hardcoded values) are kept, so runtime behaviour is unchanged.
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 */

#pragma once

#include <string>
#include "common_types.h"

/**
 * @brief Overrides kp/kd from an optional s10_pd_config.json next to policy_path.
 * @param policy_path Absolute or relative path of the policy model file.
 * @param kp Joint stiffness vector (in robot joint order), pre-filled with defaults.
 * @param kd Joint damping vector (in robot joint order), pre-filled with defaults.
 */
void LoadPdGainsFromConfig(const std::string &policy_path, types::VecXf &kp, types::VecXf &kd);
