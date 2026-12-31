# S10 SDK 编译优化与复现

基线为 [DeepRoboticsLab/sdk_deploy 的 6032068](https://github.com/DeepRoboticsLab/sdk_deploy/commit/603206852b92bdc9c7214ce55c9b5b28efe434b5)。实测平台是本地 x86_64 Docker。结果不外推到 S10 的 ARM 主机。

## 实测结果

| 计时范围 | 场景 | 原版 (s) | 优化版 (s) | 比例 | 目标上限 (s) | 结果 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| SDK 独立构建，三轮中位数 | 全量 | 30.161 | 4.605 | 15.27% | 6.032 | 通过 |
| SDK 独立构建，三轮中位数 | 改参 | 28.558 | 0.260 | 0.91% | 2.856 | 通过 |
| colcon 内的 S10 包 | 全量 | 29.522 | 4.311 | 14.60% | 5.904 | 通过 |
| colcon 内的 S10 包 | 改参 | 28.483 | 0.257 | 0.90% | 2.848 | 通过 |
| colcon 含 drdds 的工作区 | 全量 | 42.889 | 13.217 | 30.82% | 8.578 | 未达标 |
| colcon 含 drdds 的工作区 | 改参 | 29.266 | 1.005 | 3.43% | 2.927 | 通过 |

| SDK 独立构建轮次 | 原版全量 (s) | 优化版全量 (s) | 原版增量 (s) | 优化版增量 (s) |
| --- | ---: | ---: | ---: | ---: |
| 1 | 30.245 | 4.599 | 28.558 | 0.260 |
| 2 | 30.161 | 4.605 | 28.482 | 0.256 |
| 3 | 30.105 | 4.745 | 28.831 | 0.263 |

**计时范围**

1. SDK 独立构建使用同一份原版 `drdds` 安装目录作为依赖。两版各从全新的源代码副本、空构建目录和空安装目录开始。A 包含 CMake 配置、编译、链接和安装。B 保留构建和安装目录，仅修改两组数值后再构建并安装。三轮分别按原版先、优化版先、原版先执行，取各自中位数再相除。增量阈值按实测 B 计算。
2. 工作区测试从空目录执行一次 README 的 `colcon build --packages-up-to`，包含两个包的配置、全部接口生成、编译、链接、安装和 colcon 开销。再原地改参并重复同一命令。另列同次 colcon 事件日志中 `s10_sdk_deploy` 从 `JobStarted` 到 `JobEnded` 的时间。若以整个工作区为验收边界，本次全量仍超过 20%。
3. 两组都使用同一台机器、同一 Docker 容器、相同命令参数及并行度。没有使用编译缓存、预编译头或上一次的目标文件做全量测量。使用常规热文件系统页缓存，未清理宿主机页缓存。复制源文件和修改参数在计时外。计时用 Python `time.perf_counter()`，采样原值在 `summary.json`。构建或对象文件检查失败时脚本会中止。

## 改动与兼容性

- 入口不再展开整个硬件、手柄、推理和各姿态控制器。将它们分成可并行编译的源文件，缩小 Eigen 头文件范围。原版改参只重编一个 `main.cpp`，但它间接依赖 rclcpp、ONNX Runtime、Eigen 和整套 JSON 实现。优化后只编译 [policy_gains.cpp](run_policy/policy_gains.cpp)，随后重新链接和安装。避免同秒重链接时 CMake 3.22 误判已安装文件为最新。脚本同时验证新旧可执行文件不同、安装文件和链接结果一致。
- ROS 2 使用原来的 rclcpp 节点、执行器和 ROSIDL C++ 消息。[ros_node.cpp](interface/robot/ros_node.cpp) 对五个同步只读回调使用 `SubscriptionBase`，保留普通消息和借用消息处理。关节命令通过 `PublisherBase` 和 `rcl_publish` 发布。未启用进程内传输。接口设计对照 [Foxy SubscriptionBase](https://github.com/ros2/rclcpp/blob/foxy/rclcpp/include/rclcpp/subscription_base.hpp) 和 [Foxy PublisherBase](https://github.com/ros2/rclcpp/blob/foxy/rclcpp/include/rclcpp/publisher_base.hpp)。其他 ROS 发行版需核对基类接口。
- UDP 手柄使用系统 JsonCpp，新增依赖 `libjsoncpp-dev`。保留心跳、按键、摇杆及分包。修复 UDP 对手柄重复释放与退出时未回收线程的问题。键盘、UDP、DDS 可在启动时选择。独立的第三方手柄静态库没有被 S10 的 UDP 实现调用，保留为可显式构建的 `interface` 目标。
- ONNX 模型、输入和输出、关节顺序、控制周期、渐变公式保持一致。将关节名称到索引的映射替换为固定置换，减少模板实例化。模型及 ONNX Runtime 仍依赖源码目录，复测应使用相同的 `/ws` 挂载路径并保留源码目录。
- 共享包 [drdds](../drdds/CMakeLists.txt) 在 CMake 3.16 及以上、Humble/Foxy 环境对每个生成库单独做 unity 编译。保留所有消息、服务和语言绑定，嵌套消息排在使用者之前。新增嵌套类型时应复查顺序。如遇生成器不兼容，可对该包传入 `-DCMAKE_UNITY_BUILD=OFF`。本次实测两版均安装 512 个非 pyc 文件，346 个头文件、Python 文件和接口定义逐字节相同，12 个共享库路径的动态导出符号名集合一致，详见 `workspace/round-1/drdds-exports.log`。本次未在其他车型或 Foxy 下运行。

## 一键复现

所有命令从仓库根目录运行。需要含基线提交的 Git 仓库，只有源码压缩包或没有此提交的浅克隆请按下方步骤重新克隆。预留约 3 GB 测试空间，另计 Docker 镜像。脚本只在输出目录的副本中改参，不会切换分支。拿到补丁时可先在新的克隆中执行以下命令，已应用优化的工作区跳过此步。

```bash
git clone https://github.com/DeepRoboticsLab/sdk_deploy.git
cd sdk_deploy
git checkout --detach 603206852b92bdc9c7214ce55c9b5b28efe434b5
git apply --check /path/to/s10.patch
git apply /path/to/s10.patch
```

实测镜像为本机 `ros2_humble:backup`，ID 前缀 `253943f6925e`，系统 Ubuntu 22.04.5、ROS 2 Humble、rclcpp 16.0.19、Fast DDS、GCC/G++ 11.4.0、CMake 3.22.1、Make 4.3、JsonCpp 1.9.5、ONNX Runtime 1.22.0。CPU 为 Ryzen 5 5600U，6 核 12 线程，约 13 GiB 内存。原版和优化版均用 `Release`、`-O3 -DNDEBUG -fPIC -std=gnu++17`、`BUILD_PLATFORM=x86`、Unix Makefiles、6 并行任务。没有自定义编译器启动器。仿真固定 NumPy 1.24.4、SciPy 1.10.1 和 MuJoCo 3.3.7。

没有该本地镜像时，可用 [Dockerfile](scripts/benchmark/Dockerfile) 从 ROS Humble Jammy 基础镜像构建复现环境。本次另用此配方生成了 `s10-bench:humble`（Ubuntu 22.04.5、rclcpp 16.0.23），在空目录中完成优化版工作区构建，并通过默认增益 MuJoCo 闭环和 UDP 回环测试，见提交包 `results/portable.log`。表内计时均来自上面的本机镜像，该镜像还包含会自动参与接口生成的 Rust 生成器等扩展。若镜像或依赖版本不同，应在同一新镜像中重新测量两版。

```bash
docker build -t s10-bench:humble src/S10_sdk_deploy/scripts/benchmark
mkdir -p artifacts
docker run --rm --network none -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/ws" -w /ws s10-bench:humble \
  bash src/S10_sdk_deploy/scripts/benchmark/reproduce.sh
```

使用本次已有镜像时，下面两步分别准备仿真依赖和执行离线测试。重复运行要换用新的结果目录。

```bash
mkdir -p artifacts
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD/artifacts:/work" -w /work ros2_humble:backup \
  python3 -m pip install --no-cache-dir --target /work/sim-packages \
  numpy==1.24.4 scipy==1.10.1 mujoco==3.3.7
docker run --rm --network none -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/ws" -w /ws -e S10_SIM_PATH=/ws/artifacts/sim-packages ros2_humble:backup \
  bash src/S10_sdk_deploy/scripts/benchmark/reproduce.sh artifacts/acceptance
```

工作区构建时，colcon 将 `BUILD_PLATFORM` 同时传给两个包。共享消息包 drdds 会报告未使用该变量，S10 包会使用它选择 ONNX Runtime 的架构。

## 手动构建与改参

在容器内或已安装依赖的 Ubuntu 22.04 终端执行。两版使用各自独立的工作区。官方工作区路径如下。

```bash
source /opt/ros/humble/setup.bash
export CMAKE_GENERATOR="Unix Makefiles" CCACHE_DISABLE=1
export MAKEFLAGS=-j6 CMAKE_BUILD_PARALLEL_LEVEL=6 OPENBLAS_NUM_THREADS=1
colcon build --base-paths src --packages-up-to s10_sdk_deploy --event-handlers console_direct+ \
  --cmake-args -DBUILD_PLATFORM=x86 -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

单独测 SDK 时，使用两版共享的原版 `drdds` 和全新的源码副本。以下 `drdds` 为绝对路径，构建命令在副本根目录执行。

```bash
drdds=/ws/artifacts/acceptance/workspace/round-1/baseline/install/drdds
source "$drdds/share/drdds/local_setup.bash"
export CMAKE_PREFIX_PATH="$drdds:${CMAKE_PREFIX_PATH:-/opt/ros/humble}"
cmake -S src/S10_sdk_deploy -B build -DBUILD_PLATFORM=x86 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_INSTALL_PREFIX="$PWD/install"
cmake --build build --parallel 6 --target install
```

每条腿按髋 X、髋 Y、膝、轮排列，复制四次。正式源码保留默认值。下列改动仅用于测试。

| 参数 | 原值 | 测试值 |
| --- | --- | --- |
| kp | 80, 80, 80, 0 | 81, 81, 81, 0 |
| kd | 2, 2, 2, 0.8 | 2.1, 2.1, 2.1, 0.85 |

原版修改 `run_policy/s10_policy_runner.hpp` 的两行 `Vec4f`，优化版修改 `run_policy/policy_gains.cpp` 的两个数组。工作区增量重复 colcon 命令，独立 SDK 增量只重复最后一条 `cmake --build`。重新启动进程后生效。起立和趴下状态使用独立增益。轮位置增益在 S10 输出端始终强制为零。

## 运行与核验

在隔离的仿真网络中，使用默认参数重新构建工作区后，按 [README](README.md) 在同一环境的两个终端分别启动，使用 `z` 起立、`c` 进入 RL、`r` 切换阻尼。图形界面需要可用的显示环境。无头复现不需要显示器或 GPU。

```bash
# 终端 1
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
ros2 run s10_sdk_deploy rl_deploy --keyboard
```

```bash
# 终端 2
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
python3 src/S10_sdk_deploy/interface/robot/simulation/mujoco_simulation_ros2.py
```

独立 CMake 安装的程序位于 `install/lib/s10_sdk_deploy/rl_deploy`，在加载原版 `drdds` 环境后可直接执行。运行已经改过参数的工作区无头回归时，在对应容器内执行下列命令。脚本仅允许回环网卡。测试不会连接机器人。

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="${S10_SIM_PATH:-/opt/s10-sim}:$PYTHONPATH"
bash src/S10_sdk_deploy/scripts/benchmark/verify.sh artifacts/acceptance/workspace/round-1
```

无头测试使用仓库中的 `S10_track.xml`、MuJoCo 原仿真节点、真实 ROS 2 消息及随仓库提供的 ONNX 模型。检查起立、进入 RL、切换阻尼和正常退出。逐帧核对 16 个关节的 `/JOINTS_CMD`，每次包含 150 帧渐变及 50 帧稳态，检查指令和仿真状态有限、稳态动作有变化、机身高度高于起始值。

| 程序 | 输入 | 增益 | 稳态机身高度 (m) | 退出码 |
| --- | --- | --- | ---: | ---: |
| 原版 | 键盘 | 默认 | 0.4206–0.4225 | 0 |
| 原版 | 键盘 | 修改 | 0.4206–0.4226 | 0 |
| 优化版 | 键盘 | 默认 | 0.4206–0.4225 | 0 |
| 优化版 | 键盘 | 修改 | 0.4206–0.4226 | 0 |
| 优化版 | DDS | 修改 | 0.4206–0.4222 | 0 |

- 改参后第 0 帧每腿的 kp 为 16.2、16.2、16.2、0，kd 为 3.15、3.15、3.15、1.275。第 150 帧起分别为 81、81、81、0 和 2.1、2.1、2.1、0.85。所有测试都检查各腿和轮关节。
- 相同改参条件下，以固定观测输入对两版推理器分别执行两段独立的 200 帧序列。逐项比较 32,000 个浮点输出，包括位置、速度、kp、kd 和前馈扭矩，最大绝对差为 0.0。这是确定性输入对照，闭环仿真的墙钟调度有波动。
- 原版和优化版的 20 个消息类型及 1 个服务的请求和响应均通过序列化往返。检查话题类型、可靠性、持久性。Fast DDS 对远端历史和队列深度报告 UNKNOWN 和 0，因此未从远端验证深度。
- DDS 测试发送 G12/G20 按键和非零速度命令。UDP 测试在回环地址核对心跳、分包按键、无效输入、摇杆值及正常退出，未连接物理手柄。

## 日志与实机待验项

`workspace/` 和 `sdk/` 下各有 `environment.log` 与 `summary.json`。每轮的 `baseline/`、`optimized/` 都有 `full.log`、`incremental.log`、`gains.diff`、`sources.sha256` 与 `result.json`。工作区额外保留 colcon 事件、`policy.log`、`drdds.log`、`default.log`、`changed.log`、`dds.log` 和 `gamepad.log`。测试副本最终是改参状态，勿将其作为默认部署包。

- 由云深处团队在同一 S10 上使用相同的固件、SDK 模式、系统、工具链、散热与并行度重测。以实际 ROS 发行版为准，原手册 ARM 环境为 Foxy。预先安装 JsonCpp 开发包，核对 ARM ONNX Runtime、rclcpp 接口和 drdds 生成器。
- 在目标机仓库根目录加载 ROS 后，分别运行 `python3 src/S10_sdk_deploy/scripts/benchmark/build.py artifacts/arm-ws --scope workspace --platform arm --jobs 6` 和加载原版 drdds 后的 `python3 src/S10_sdk_deploy/scripts/benchmark/build.py artifacts/arm-sdk --scope sdk --platform arm --jobs 6 --rounds 3`。实机计时也需保留完整 Git 仓库。若并行度按硬件调整，两版必须相同。确认实际验收以单包还是含依赖的完整工作区计时。
- 依照厂商实机流程，由现场人员核对关节顺序、方向、消息频率、队列深度、状态切换、遥控和失联处理、限幅与紧急停止。记录 5 ms 控制周期和 20 ms 推理周期的延迟与抖动，确认默认增益和经批准的改参版本分别在前 150 帧和稳态生效。实机验证完成前，仿真用增益不作为部署建议。
