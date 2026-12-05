# S10 SDK build optimization — bounty 02

[悬赏原文](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)：完整干净构建 ≤0.20A，等效 kp/kd 修改增量 ≤0.10B。

当前报告使用同机 GCC / CMake / GNU Make、8 路并发和上游各包默认优化级别。此前 Ninja / 全局 Release 记录保留为历史资料，本轮判定以当前报告为准。

| 入口 | 全量中位数 | 占原版 A | kp/kd 增量中位数 | 占原版 B |
| --- | ---: | ---: | ---: | ---: |
| 原版 colcon / Make | 49.853 s | 100.00% | 37.031 s | 100.00% |
| 优化 colcon / Make | 10.891 s | 21.85% | 1.147 s | 3.10% |
| 优化统一 CMake / Make | 9.618 s | 19.29% | 0.376 s | 1.01% |

同入口 colcon 的全量比例为 21.85%，未达到 20%。统一 Make 入口的中位数为 19.29%，逐轮最差 20.007%，仍缺稳定余量。两种入口的增量均通过 10% 门槛。**全量 15% / 10% 冲刺目标尚未实现，未完成全部严格验收。**

S10 / RK3588、原生 ARM/Foxy 及机载实时性尚待验证。统一入口重组两个包的构建图，原版和优化版编译工具相同，但入口命令不同；不能把该数据写成同 colcon 命令成绩。

## 构建

激活现有 ROS underlay 后，在仓库根目录执行：

```bash
python3 build_sdk.py --jobs 8 --platform x86
source install/setup.bash
ros2 run s10_sdk_deploy rl_deploy
```

默认采用 GNU Make，drdds 保持无 `-O`，SDK 保持 `-O3 -DNDEBUG`。原有 `colcon build --packages-up-to s10_sdk_deploy` 仍支持。原生 ARM 使用 `--platform arm`；该选项不配置交叉编译。改变策略增益请编辑 `src/S10_sdk_deploy/run_policy/policy_gains.cpp`，再运行同一构建命令。默认腿关节 80/2、轮关节 0/0.8。

## 验证与复现

[完整报告](RESULTS.zh-CN.md) · [复测步骤](REPRODUCE.zh-CN.md) · [机器可读摘要](summary.json) · [脚本和原始记录](reproduction/)

保留全部 C/C++/Python 消息与服务、Fast DDS 和 introspection 目标。验证覆盖 473 个生成文件、22 个消息/服务类型、744 组协议对照、64,000 个真实 ONNX 输出，以及键盘、DDS、UDP 手柄、改参和 Best Effort 传感器的 MuJoCo 联调。还包括生成头丢失恢复、同秒安装修复、DESTDIR/strip 和线程正常析构。

ROS 封装覆盖本 SDK 的默认 context / 回调组、进程间固定类型收发，不是通用 rclcpp API 的替代品。云端延迟样本有波动，不承诺机载实时性不退化。

上游固定提交：`aebe93a7db39ecfec01af40ba269b8456b733d94`。`reproduction/task02.patch` 包含当前生产代码；完整校验表为 `reproduction/SHA256SUMS.json`。
