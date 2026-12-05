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

计时覆盖配置、消息生成、全部编译、链接、安装和环境脚本生成；不计环境安装和删除旧目录。每次预读两包源码，使用既有操作系统文件缓存；不清除内核页缓存，不复用目标文件、PCH 或消息生成结果。记录命令、退出码、源码差异、重编译对象、编译数据库、CMake 配置与安装/构建二进制哈希。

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

v6 正式数据在 `evidence/make_final_v6`，功能记录在 `evidence/validation_v6`，环境和诊断在 `evidence/v6`。v5 的计时、功能和版本对照记录作为历史保留。`make_final_v4/validation_v4` 是旧 EPYC 主机记录，更早资料也仅作历史用途。


## v5 云端环境恢复记录

本轮工作区恢复在 Intel Xeon Platinum 8573C，旧 v4 为 AMD EPYC 9V74。重新测原版 A/B，不能沿用旧机器的秒数。`evidence/v5/environment.json` 记录本机配置和工具版本；部分沙箱系统不支持 lscpu，保留返回错误并同时记录 /proc/cpuinfo 与 CPU 亲和性。

使用精确 conda 环境清单恢复时，还需恢复 pip 覆盖层。原环境的 empy 为 3.3.4，而显式 conda 清单本身可能安装 empy 4；后者与当前 ROSIDL 不兼容。云端恢复采用：

```bash
python -m pip install --no-build-isolation empy==3.3.4
python -m pip install --no-build-isolation mujoco==4.1.0 glfw==2.11.0 PyOpenGL==3.1.10 scipy==1.17.1
```

这是重建相同云端环境的记录，不是要求升级目标机软件。第一次因 empy 不兼容而失败的构建不纳入 A/B。两边正式测试使用同一恢复后的环境。仿真依赖安装不计入编译计时。

生成依赖回归现在覆盖新增嵌套消息及服务，以及 C/C++ 生成头同时丢失后的恢复。若需复测原 colcon 入口，先完成一次 colcon 构建，然后设置 `S10_VALIDATION_BUILDER=colcon` 并重新运行生成内容、编译选项及 `regeneration_validation.py`；后者最后恢复原始消息集并干净重建。

`compare_versions.py` 提供已发布 v4 与本轮候选三轮交替比较，用于判断改动净收益；它不产生悬赏原版 A。准备 v4 与候选工作区后通过 `--previous`、`--candidate`、`--output` 指定目录。`compare_json.py` 是未保留的单文件容器试验，需先构建候选并用 `--workspace` 指定，不能把其结果当全量成绩。

## v6 私有解析器复测

本轮只新增固定版本 RapidJSON 私有解析适配，构建入口与编译选项保持原条件。以已发布 v5 的 nlohmann 适配器作为原始字节对照：

```bash
git -C sdk_candidate worktree add --detach ../sdk_previous 792611194b41df21f84203609839bac2b3f1a213
export S10_PREVIOUS_WORKSPACE="$PWD/sdk_previous"
python3 json_parser_differential.py
```

脚本使用长度指定的原始字节输入，保存十六进制用例、双方输出与差异，覆盖 UTF-8/BOM/NUL、重复键、数值边界、深层嵌套和随机畸形输入。标准错误日志另存，协议行为比较不要求两种解析器的诊断文案相同。`gamepad_differential.py` 继续使用原始 SDK 进行完整接口对照。

v6 主验证入口是 colcon；设 `S10_VALIDATION_BUILDER=colcon`，从 `install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy` 运行主程序，再按上文执行所有功能检查。`compiler_timing.py` 仅用于诊断，不得加入正式计时命令。v6 环境恢复到 EPYC 后重新生成 A/B，不能与 v5 Xeon 秒数混用。
