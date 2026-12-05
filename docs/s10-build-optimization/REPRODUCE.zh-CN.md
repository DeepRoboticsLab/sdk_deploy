# S10 悬赏 02：GNU Make 复测步骤

本轮保留原有工具链与各包默认编译优化级别。`drdds` 默认无 `-O`，SDK 为 `-O3 -DNDEBUG`；两边使用 GNU Make、相同并发与缓存条件。统一入口改动构建图；同入口 colcon 结果另列。

## 准备

将本目录的 `reproduction/` 整体复制到独立工作目录，以下命令在该目录执行。先激活机器现有的 ROS 环境。不要为了复测升级或替换目标机工具链。

```bash
git clone https://github.com/DeepRoboticsLab/sdk_deploy.git sdk_deploy
git -C sdk_deploy checkout aebe93a7db39ecfec01af40ba269b8456b733d94
git -C sdk_deploy worktree add --detach ../sdk_candidate aebe93a7db39ecfec01af40ba269b8456b733d94
git -C sdk_candidate apply ../task02.patch
```

云端使用 Debian 13 / RoboStack Humble / GCC 15.3.0 / CMake 3.28.4 / Python 3.11。精确环境见 `evidence/ros-environment-explicit.txt` 和 `evidence/pip-freeze.txt`。这些是云端复现配置，不代表 S10 的机载环境。

## 三轮计时

```bash
python3 benchmark_matrix.py --baseline sdk_deploy --optimized sdk_candidate \
  --output results --jobs 8 --repeats 3 --platform x86
```

每轮依次构建原版、优化版 colcon、优化版统一入口，第 2 轮交换两个优化入口顺序。每种入口单独删除 `build/install/log` 后完整构建，再仅改腿关节 kp/kd：80/2 → 81/2.1，测增量。轮关节保持 0/0.8。只对上述专用工作区运行脚本，清理操作会删除其构建结果。

计时覆盖配置、消息生成、全部编译、链接、安装和环境脚本生成；不计环境安装和删除旧目录。文件系统缓存同样预热，不复用目标文件、PCH 或消息生成结果。记录命令、退出码、源码差异、重编译对象、编译数据库、CMake 配置与安装/构建二进制哈希。

套件恢复源码默认增益，但最后一次安装程序仍可能含测试增益。运行前重建：

```bash
python3 sdk_candidate/build_sdk.py --platform x86 --jobs 8
source sdk_candidate/install/setup.bash
```

新入口默认 `--generator 'Unix Makefiles' --build-type default`。`Release` 和 `Ninja` 可用于独立实验，本轮主结果不使用它们。

原有入口：

```bash
cd sdk_candidate
CMAKE_BUILD_PARALLEL_LEVEL=8 MAKEFLAGS=-j8 colcon build \
  --packages-up-to s10_sdk_deploy --cmake-args -G 'Unix Makefiles' -DBUILD_PLATFORM=x86
```

## 功能检查

在材料根目录执行，并确保已经生成优化版统一入口的完整构建结果：

```bash
export S10_VALIDATION_WORKSPACE="$PWD/sdk_candidate"
export S10_BASELINE_WORKSPACE="$PWD/sdk_deploy"
export S10_VALIDATION_BUILDER=combined
export S10_VALIDATION_PLATFORM=x86
export S10_VALIDATION_OUTPUT="$PWD/validation_results"
source sdk_candidate/install/setup.bash
export ROS_DOMAIN_ID=167 ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/fastdds_local.xml"
python3 generated_content_validation.py
python3 flags_validation.py
python3 normalize_validation.py
python3 gamepad_differential.py
python3 shutdown_validation.py
python3 introspection_validation.py
python3 message_roundtrip.py validation_results/message_roundtrip.json
python3 transport_validation.py
python3 policy_validation_v2.py --regenerate-baseline
```

真实 ONNX 对照执行默认/修改增益各 400 步，共 64,000 个控制输出。`--regenerate-baseline` 在本机从原版重建参考数据，不依赖其它平台的浮点结果。该脚本临时改参，结束后恢复源码并重建默认程序。

仿真需现有 MuJoCo、NumPy 与 ROS Python 依赖：

```bash
python3 validation_build.py validation_main_dds.cpp validation_results/rl_deploy-dds
python3 validation_build.py validation_main_gamepad.cpp validation_results/rl_deploy-gamepad
python3 runtime_smoke.py --workspace sdk_candidate \
  --binary sdk_candidate/install/combined/lib/s10_sdk_deploy/rl_deploy \
  --output validation_results/runtime-keyboard --kp 80 --kd 2
python3 runtime_smoke.py --workspace sdk_candidate \
  --binary validation_results/rl_deploy-dds --input dds \
  --output validation_results/runtime-dds --kp 80 --kd 2
python3 runtime_smoke.py --workspace sdk_candidate \
  --binary validation_results/rl_deploy-gamepad --input gamepad \
  --output validation_results/runtime-gamepad --kp 80 --kd 2
python3 runtime_smoke.py --workspace sdk_candidate \
  --binary validation_results/policy/rl_deploy-modified \
  --output validation_results/runtime-modified --kp 81 --kd 2.1
python3 runtime_smoke.py --workspace sdk_candidate \
  --binary sdk_candidate/install/combined/lib/s10_sdk_deploy/rl_deploy \
  --sensor-reliability best_effort --output validation_results/runtime-best-effort --kp 80 --kd 2
python3 regeneration_validation.py
```

最后一项临时新增、修改并删除测试消息，检查删除生成头后的恢复、同秒同大小安装与 `DESTDIR --strip`，最后干净重建原始消息集。ROSIDL 本身不会在普通增量安装时清除已删除消息遗留文件；删除消息后的干净重建会清理这些文件。

生产环境默认 Reliable。只有确认目标机 JOINTS_DATA / IMU_DATA 发布端需要 Best Effort 时，才使用 `S10_SENSOR_RELIABILITY=best_effort`；该设置不改变关节命令发布的可靠性。

## S10 / RK3588

在目标机确认 CPU、ROS 版本与原生编译器。上游文档使用 Foxy，实际系统以机器为准。没有自动升级工具链的步骤。

```bash
source /opt/ros/foxy/setup.bash
S10_RETEST_JOBS=8 S10_RETEST_OUTPUT=rk3588_results bash hardware_retest.sh
```

脚本记录 CPU、内存、工具版本、调频与温度，然后执行同机三轮测试。`--platform arm` 仅选择原生 ARM SDK 库，不配置交叉编译。若机器采用 4 路并行，两边都设 4，重新产生 A/B。

机载策略验证设置 `S10_VALIDATION_PLATFORM=arm`，使用 `policy_validation_v2.py --regenerate-baseline` 生成该机器自己的参考值。还需完成键盘、DDS、UDP 手柄三种输入、kp/kd 实际输出、200 Hz 控制周期、通信 P99/P99.9、丢包/断连、正常退出和实际运动验证。云端非实时延迟记录不能替代这些项目。

CMake 低于 3.16 时不能使用统一入口；原 colcon 入口会回退部分 Unity/OBJECT 优化，其性能需单独测量。不要将不同 CMake/GCC/Make、并发、缓存或优化级别的成绩混为一组。

本轮正式数据在 `evidence/make_final_v4`，功能记录在 `evidence/validation_v4`；旧 `final_v3/validation_v2` 仅保留为历史材料。
