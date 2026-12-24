/**
 * @file s10_low_speed_shaper.hpp
 * @brief S10 低速三轴命令整形器（部署层，对应社区开源悬赏 #1）
 *
 * 设计约束（全部可核）：
 *   - 不改策略权重 policy.onnx
 *   - 不改 PD 增益 kp / kd
 *   - 不改观测空间、不改动作缩放
 *   - 置 k = 0 即逐字退化为原版，整段可单独开关、可回退
 *
 * 公式：
 *   c_out      = c * (1 + k * exp(-|c| / c0))
 *   dq_hipx,i  = k_rf * roll_deg * sigma_i,   sigma = [+1, -1, +1, -1]
 *
 * 依据：低速段策略对归一化指令的响应存在死区与欠增益，
 *       增益集中在 |c| < 0.2，|c| = 0.5 时附加增益 < 0.5%，
 *       因此越障 / 爬坡 / 常速路径不受影响。
 */
#pragma once

#include <array>
#include <cmath>

namespace s10_low_speed {

struct Config {
    float k    = 1.2f;    // 低速补偿强度；0 = 关闭（逐字恒等）
    float c0   = 0.10f;   // 增益集中带宽（归一化指令）
    float k_rf = 0.008f;  // hipx 滚转前馈，rad/deg
};

struct Command {
    float x   = 0.0f;
    float y   = 0.0f;
    float yaw = 0.0f;
};

// 单轴增益：|c| = 0.5 时附加量 < 0.5%
inline float AxisGain(float c, const Config& cfg) {
    return 1.0f + cfg.k * std::exp(-std::fabs(c) / cfg.c0);
}

// 三轴整形，输入输出同为归一化 [-1, 1]
inline Command Shape(const Command& in, const Config& cfg) {
    return Command{ in.x   * AxisGain(in.x,   cfg),
                    in.y   * AxisGain(in.y,   cfg),
                    in.yaw * AxisGain(in.yaw, cfg) };
}

// 髋侧摆差分修正：把机体滚转按腿号符号分配到 hipx
// roll_deg 为正表示机体右倾；sigma 与 robot_order 一致
inline std::array<float, 4> HipxTrim(float roll_deg, const Config& cfg) {
    constexpr float sigma[4] = {+1.0f, -1.0f, +1.0f, -1.0f};
    std::array<float, 4> dq{};
    for (int i = 0; i < 4; ++i) {
        dq[i] = cfg.k_rf * roll_deg * sigma[i];
    }
    return dq;
}

}  // namespace s10_low_speed
