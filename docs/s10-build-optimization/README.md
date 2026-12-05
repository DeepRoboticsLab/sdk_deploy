# S10 SDK build optimization — bounty 02

关联 [开源悬赏 2](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)。v6 于 2026-12-06 完成同机三轮云端测试：保留原 colcon + GNU Make 入口、同一工具链、8 路并行和原优化级别。

| 指标 | 原版中位数 | 优化中位数 | 剩余比例 | 要求 |
| --- | ---: | ---: | ---: | ---: |
| 全量 | 50.242 s | 9.642 s | **19.19%** | ≤20% |
| kp/kd 增量 | 37.710 s | 0.975 s | **2.58%** | ≤10% |

三轮逐对全量均通过，最差为 19.95%，余量较小。全量 15% / 10% 冲刺目标未达到；S10/RK3588 实测和官方验收尚未完成。旧 v5 的 22.84% 属于另一台 Xeon 主机，本轮重新测量原版 A/B，不混用秒数。

## 构建

激活机器已有 ROS 环境，在仓库根目录执行原有入口：

```bash
CMAKE_BUILD_PARALLEL_LEVEL=8 MAKEFLAGS=-j8 colcon build \
  --base-paths src/drdds src/S10_sdk_deploy --packages-up-to s10_sdk_deploy \
  --executor sequential --cmake-args -G 'Unix Makefiles' -DBUILD_PLATFORM=x86
source install/setup.bash
ros2 run s10_sdk_deploy rl_deploy
```

原生 ARM 将 BUILD_PLATFORM 改为 arm，保留目标机工具链。修改增益编辑 `src/S10_sdk_deploy/run_policy/policy_gains.cpp`。统一入口 `python3 build_sdk.py --jobs 8 --platform x86` 仍保留，成绩在报告中单列。

## 改动与验证

本轮以固定版本 RapidJSON 头文件替换私有手柄解析实现，兼容重复键、数值边界与 UTF-8；其余优化沿用 v5。通过 7,180 组原始字节解析差分、744 组完整协议差分、473 个生成文件对比、64,000 个真实 ONNX 输出、五组 MuJoCo 联调、ROS 传输以及生成依赖/安装回归。

[完整报告](RESULTS.zh-CN.md) · [复现步骤](REPRODUCE.zh-CN.md) · [v6 实验记录](EXPERIMENTS.v6.md) · [机器可读摘要](summary.json) · [脚本和原始证据](reproduction/)

完整生产修改见 `reproduction/task02.patch`，材料校验表为 `reproduction/SHA256SUMS.json`。ROS 封装适用于本 SDK 默认 context/回调组的固定类型进程间收发；机载实时性需单独复测。
