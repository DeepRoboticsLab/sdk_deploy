# S10 低速三轴命令整形（部署层补丁）

对应社区开源悬赏 #1：山猫 S10 响应低速运动指令（t/336）。
提交帖：9DOF 骨架版首批数据 · 悬赏 1 应答（t/360）。

## 1. 改动边界

只做一件事：在用户命令进入 SDK 之前整形。

| 项 | 是否改动 |
|---|---|
| 策略权重 policy.onnx | 否，原版逐字节未动 |
| PD 增益 kp / kd | 否 |
| 观测空间 | 否 |
| 动作缩放 | 否 |
| 部署层命令整形 | 是，唯一改动 |

Config::k = 0 时 AxisGain() 恒等于 1，输出与输入逐字相同，等价于未打补丁。

## 2. 接入点

官方 sdk_deploy 的命令入口是 src/S10_sdk_deploy/interface/user_command/dds_command_interface.hpp 的 SteerCallback()：

```cpp
usr_cmd_->forward_vel_scale   = msg->data.x;
usr_cmd_->side_vel_scale      = msg->data.y;
usr_cmd_->turnning_vel_scale  = msg->data.yaw;
```

改为：

```cpp
#include "user_command/s10_low_speed_shaper.hpp"
const auto shaped = s10_low_speed::Shape({msg->data.x, msg->data.y, msg->data.yaw}, shaper_cfg_);
usr_cmd_->forward_vel_scale   = shaped.x;
usr_cmd_->side_vel_scale      = shaped.y;
usr_cmd_->turnning_vel_scale  = shaped.yaw;
```

髋侧摆修正在 RL 控制态下发关节目标前叠加：

```cpp
const auto dq = s10_low_speed::HipxTrim(roll_deg, shaper_cfg_);
```

两处合计约 6 行侵入，均可独立开关。

## 3. 参数

| 参数 | 取值 | 作用 | 依据 |
|---|---|---|---|
| k | 1.2 | 低速补偿强度 | k=0.9 时 yaw 同向 14/20 且跨零；k=1.2 时 18/20 不跨零 |
| c0 | 0.10 | 增益集中带宽 | 增益只作用于 abs(c) < 0.2，abs(c)=0.5 时附加小于 0.5% |
| k_rf | 0.008 rad/deg | hipx 滚转前馈 | 静态侧倾覆角 27.2°，滚转峰值 8-9°，取 30% 余量内 |

## 4. 已测结果

纯仿真、平地、10 s、seed 0-99，三轴各 100 次初值扰动：

| 指令 | 中位 | p10-p90 | 同向 | 摔倒 |
|---|---|---|---|---|
| linear_x 0.05 | 0.0503 m/s (+0.6%) | 0.0460-0.0616 | 100/100 | 0 |
| linear_y 0.05 | 0.0364 m/s (-27.2%) | 0.0233-0.0542 | 100/100，体系 99/100 | 0 |
| angular_yaw 0.05 | 0.0570 rad/s (+14.0%) | 0.0069-0.3056 | 87/100 正半径 | 0 |

总计 300 次仿真，0 摔。

复现材料与逐次原始数据：gitee.com/l56459543/s10-low-speed-3axis（MIT）

## 5. 边界

- y 轴在 0.05-0.436 区间被钳在约 0.05 m/s，是已知代价，写在提交帖「已知限制」。
- 越障 / 步态 / 关节温度按「带外恒等」结构论证，未经实机验证。
- 真机需重标 k_rf：它是标定量，不是能力量。
