# S10 SDK build optimization — bounty 02

关联 [开源悬赏 2](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)。v5 于 2026-12-06 使用同机 GCC / CMake / GNU Make、8 路并发与上游默认优化级别完成三轮复测。

| 构建入口 | 全量中位数 | 占 A | 增量中位数 | 占 B |
| --- | ---: | ---: | ---: | ---: |
| 原版 colcon + Make | 90.770 s | 100.00% | 67.539 s | 100.00% |
| 优化 colcon + Make | 20.732 s | 22.84% | 1.542 s | 2.28% |
| 优化统一 CMake + Make | 17.378 s | 19.14% | 0.608 s | 0.90% |

**同入口全量 22.84%，尚未达到 20%。统一入口中位数 19.14%，但最差逐轮 25.87%，未稳定达标。** 增量三轮均通过 10% 门槛。全量 15% / 10% 冲刺目标尚未实现，S10/RK3588 实测及官方验收尚未完成。

统一入口仍使用同一编译工具，但重组了两个包的构建图，不能当作原 colcon 入口成绩。历史 EPYC 秒数与本轮 Xeon 秒数分开保留。

## 构建

激活现有 ROS underlay 后在仓库根目录执行：

```bash
python3 build_sdk.py --jobs 8 --platform x86
source install/setup.bash
ros2 run s10_sdk_deploy rl_deploy
```

默认 GNU Make；drdds 默认无 `-O`，SDK `-O3 -DNDEBUG`。原有 `colcon build --packages-up-to s10_sdk_deploy` 仍支持。原生 ARM 使用 `--platform arm`，不配置交叉编译。修改增益请编辑 `src/S10_sdk_deploy/run_policy/policy_gains.cpp`。

## 材料

[完整报告](RESULTS.zh-CN.md) · [复现步骤](REPRODUCE.zh-CN.md) · [实验记录](EXPERIMENTS.v5.md) · [机器可读摘要](summary.json) · [脚本及原始记录](reproduction/)

保留全部 drdds 语言后端和 SDK 输入功能。验证覆盖生成文件、消息/服务、符号与编译选项、744 组协议差分、64,000 个真实 ONNX 输出、五组 MuJoCo 联调，以及两个入口的生成依赖和安装恢复。

ROS 封装面向本 SDK 默认 context / 回调组的进程间固定类型收发，不是通用 rclcpp API 替代品。机载实时性需单独验收。当前生产修改由 `reproduction/task02.patch` 提供，材料校验表为 `reproduction/SHA256SUMS.json`。
