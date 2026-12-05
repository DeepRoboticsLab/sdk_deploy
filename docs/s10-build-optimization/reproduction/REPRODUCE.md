# S10 悬赏任务 02 复现材料

PR 中的脚本与关键日志以文本形式保存在 `reproduction/`。先将整个 `reproduction/` 目录复制到独立工作目录，以下命令在该目录执行。生成脚本将重新生成完整日志、编译数据库和配置快照；本次提交保留各轮命令、参数差异、重编译对象、退出码、二进制哈希与构建输出。

上游：<https://github.com/DeepRoboticsLab/sdk_deploy>

固定提交：`aebe93a7db39ecfec01af40ba269b8456b733d94`。

任务原文：<https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337>。

本包交付构建优化补丁、完整计时脚本、推理/仿真验证脚本和实测日志。是否达到悬赏条件，以结果报告的两项指标及 S10 实机复测为准。

## 1. 取得两个独立工作区

在本材料目录下执行；需要 Git、Python 3、ROS 2、CMake 和 Ninja。

```bash
git clone https://github.com/DeepRoboticsLab/sdk_deploy.git sdk_deploy
git -C sdk_deploy checkout aebe93a7db39ecfec01af40ba269b8456b733d94
git -C sdk_deploy worktree add --detach ../sdk_candidate aebe93a7db39ecfec01af40ba269b8456b733d94
git -C sdk_candidate apply ../task02.patch
```

`benchmark.py` 只构建 `drdds` 和 `S10_sdk_deploy`，不构建其它机器人型号的包。原版和优化版保持相同构建范围。

## 2. 云端环境

实测环境为 Debian 13 x86-64、RoboStack ROS 2 Humble、GCC 15.3.0、CMake 3.28.4。它与 S10 机载工具链不同。

`evidence/ros-environment-explicit.txt` 记录 Conda 包的精确下载版本；`evidence/pip-freeze.txt` 记录 Python 包版本。安装依赖不计入构建计时。

使用 micromamba 的参考安装命令：

```bash
micromamba create -y -p "$PWD/ros_env" -c robostack-humble -c conda-forge \
  --strict-channel-priority ros-humble-ros-base compilers cmake=3.28 ninja \
  colcon-common-extensions python=3.11
micromamba run -p "$PWD/ros_env" python -m pip install \
  empy==3.3.4 'numpy<2' mujoco==4.1.0 scipy==1.17.1
```

需要严格复现同一工具链时，优先使用 explicit 文件创建环境，再按 pip-freeze 中的测试依赖安装。SDK 自带的 Eigen 和 ONNX Runtime 使用固定上游提交中的版本。

## 3. 同机完整计时

激活 ROS 环境后执行：

```bash
python benchmark_suite.py --baseline sdk_deploy --optimized sdk_candidate \
  --optimized-builder combined --output results --jobs 8 --repeats 3 --platform x86
```

脚本交替运行原版与优化版，每组先清除工作区中的 `build/`、`install/`、`log/`，全量构建后仅改变 kp、kd 并做增量构建。请使用本次创建的两个专用工作区，避免清除其它工程的构建输出。

两边均使用 Release / `-O3 -DNDEBUG`、Ninja、8 个编译任务、同一编译器和 ROS 依赖。文件系统缓存预热；没有编译结果缓存、预置目标文件或跨工作区复用构建产物。原版使用 colcon，优化版使用补丁中的 build_sdk.py，将两个包放到一个 CMake/Ninja 依赖图中。两边均计入构建入口启动、配置、代码生成、编译、链接、安装及环境脚本生成。新构建目录无任何预存结果；不复用 PCH，不用 ccache/sccache。

增量改动：每条腿的三个关节 kp 从 80 改为 81，kd 从 2 改为 2.1；轮关节仍为 kp=0、kd=0.8。原版修改 `run_policy/s10_policy_runner.hpp`，优化版修改 `run_policy/policy_gains.cpp`。

每个场景生成 `.log`、`.json`、`compile_commands.json`、`ninja_log`、`CMakeCache.txt`。JSON 记录命令、时间、退出码、重编译目标列表、Git diff 和二进制 SHA-256。套件完成后恢复源码中的默认增益；最后构建出的二进制仍含测试增益，如需运行默认值需重新构建。

## 4. 真实 ONNX 策略验证

```bash
mkdir -p probe_results
python build_probe.py sdk_deploy probe_results/baseline
python build_probe.py sdk_candidate probe_results/optimized
probe_results/baseline sdk_deploy/src/S10_sdk_deploy/policy/policy.onnx 80 2 > probe_results/baseline.csv
probe_results/optimized sdk_candidate/src/S10_sdk_deploy/policy/policy.onnx 80 2 > probe_results/optimized.csv
```

`policy_probe.cpp` 调用生产代码中的真实 ONNX 模型，连续执行 400 次推理，覆盖启动增益渐变与第 150 次切换点。检查 16 个关节增益、输出有限性，并导出每帧 16×5 控制矩阵。对默认增益、修改增益分别比对，不能只看编译成功。

## 5. MuJoCo 无界面联调

先构建要测试的工作区，随后：

```bash
source sdk_candidate/install/setup.bash
export ROS_DOMAIN_ID=167
export ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_local.xml"
python runtime_smoke.py --workspace sdk_candidate \
  --binary sdk_candidate/install/combined/lib/s10_sdk_deploy/rl_deploy \
  --output runtime_results --kp 80 --kd 2
python message_roundtrip.py message_roundtrip.json
```

该测试只连接本地 MuJoCo 仿真，执行站立、RL 控制、阻尼切换，记录 `/JOINTS_CMD` 中的增益和物理状态。若二进制使用 81 / 2.1，须相应修改测试命令的 `--kp`、`--kd`。本地单播 DDS 配置用于云环境接口枚举受限的情况。

## 6. S10 / RK3588 复测

上游 S10 README 的机载步骤使用 `/opt/ros/foxy/setup.bash` 和 `BUILD_PLATFORM=arm`。在确认机器实际系统与工具链后，使用该机器已有的 ROS 环境，不要直接用云端 Humble 结果代替实机验收。

```bash
source /opt/ros/foxy/setup.bash
python3 benchmark_suite.py --baseline sdk_deploy --optimized sdk_candidate \
  --optimized-builder combined --output rk3588_results --jobs 8 --repeats 3 --platform arm
```

记录实际 CPU 型号、内存、存储、内核、ROS / GCC / CMake 版本、CPU 调频策略、温度与后台负载；原版与优化版保持一致。若使用 4 个并行任务，两边均改为 4 并重新测量 A、B。清洁全量必须包含重建 `drdds`，不能只清理 S10 包。

最终验收仍需在同一台 S10 上核对全量 ≤0.20A、增量 ≤0.10B，并确认模型推理、键盘、DDS、手柄入口和输出增益正常。云端结果不能替代实机验收，也不构成官方奖励资格确认。--platform arm 用于原生 ARM 环境，不是完整的交叉编译工具链配置。

## 7. 新构建入口与接口保留

```bash
# 在已激活 ROS underlay 的环境执行：
python3 sdk_candidate/build_sdk.py --jobs 8 --platform x86
source sdk_candidate/install/setup.bash
```

为了使用 Ninja 的显式依赖优化，建议两边统一使用 CMake >= 3.27。更旧 CMake 会保留部分原有依赖，性能需重测；最低统一构建入口版本为 3.16。两个原 ROS 包仍支持 colcon，正式优化指标使用 combined 入口；colcon 兼容构建的耗时另行列示。

完整生成并安装 drdds 的 C/C++、Fast DDS、introspection、Python、20 个消息与 1 个服务（含请求/响应），以及 rl_deploy。三个控制输入入口均保留，默认仍是键盘。SDK 源码中的 ROS 传输封装仅覆盖本项目使用的默认 context、默认回调组、进程间 typed pub/sub，不是通用 rclcpp API 的替代品。

构建脚本会核对配置参数和工具链环境；普通增量由 Ninja 跟踪依赖。安装后对可执行文件执行 copy_if_different，避免 CMake 同秒同大小文件的时间戳判断留下旧版本。benchmark.py 同时记录构建文件和安装文件 SHA-256，combined 构建若不一致即判为失败。

## 8. 完整验证与数据定位

新验证脚本约定工作区名称为 sdk_deploy / sdk_candidate，位于材料目录下。先执行正式构建，再运行：

```bash
python gamepad_differential.py
source sdk_candidate/install/setup.bash
export ROS_DOMAIN_ID=167 ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_local.xml"
python generated_content_validation.py
python introspection_validation.py
python message_roundtrip.py evidence/validation_v2/message_roundtrip.json
python transport_validation.py
python policy_validation_v2.py
python validation_build.py validation_main_dds.cpp evidence/validation_v2/rl_deploy-dds
python runtime_smoke.py --workspace sdk_candidate \
  --binary evidence/validation_v2/rl_deploy-dds --input dds \
  --output evidence/validation_v2/runtime-dds --kp 80 --kd 2
```

policy_validation_v2.py 会临时修改优化工作区的 kp/kd，完成真实 ONNX 输出对照、增量重建和安装文件校验，随后恢复默认源码并重建。它使用随包提供的本次 x86 原版 CSV；ARM 上须先用 build_probe.py --platform arm 生成同机原版参考数据。

正式三轮数据为 evidence/final_v3；功能记录为 evidence/validation_v2。最终套件恢复的是源码默认参数，套件结束时安装程序仍是最后一轮修改参数版本，运行默认值前执行一次 build_sdk.py。报告生成时已完成这次恢复构建。

transport_validation.py 的功能阶段逐批确认 6 类消息，各 100 条；性能观察阶段以不追赶过期 tick 的 200 Hz 周期发送 800 条关节指令。延迟数据来自非实时云端环回链路，不作为实体机器人实时性承诺。
