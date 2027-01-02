# 山猫 S10 SDK 编译测试

本分支以 [DeepRoboticsLab/sdk_deploy 的 4aea16e](https://github.com/DeepRoboticsLab/sdk_deploy/tree/4aea16eae38dca32fe067cdd462cba0524fb8126) 为基准，对应[云深处第 2 题](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)。

## 在 macOS 或 Linux 上复测

在优化版仓库根目录运行以下命令。需要 Bash、Git 与正在运行的 Docker。镜像固定为 ROS 2 Jazzy 官方镜像，首次使用需要拉取镜像。容器启动时关闭外部网络，使用独立共享内存。测试不会连接机器人。

```bash
bash tools/reproduce_s10.sh
```

脚本把基准 commit 的两个原始包与当前工作区的候选包分别复制到一次性容器中，不会从本地工作区读取编译缓存。结果放在与仓库同级的新 s10-results.* 目录。默认四路并行，三轮交替。可用环境变量 JOBS 和 ROUNDS 指定其他测试条件，前后版本会使用相同设置。默认不设置等待时间。ARM64 和四路并行时，对照测试后再对候选版连续全量编译二十次。可用 REPEAT_RUNS 调整次数。计时覆盖完整 colcon 命令。请先查看目录内的《验收报告.md》。脚本成功结束表示检查完成，是否达到耗时要求以报告为准。

若从补丁恢复，在相同基线的干净仓库执行以下命令。

```bash
git clone https://github.com/DeepRoboticsLab/sdk_deploy.git
cd sdk_deploy
git switch --detach 4aea16eae38dca32fe067cdd462cba0524fb8126
git apply --check ../s10-build.patch
git apply ../s10-build.patch
bash tools/reproduce_s10.sh
```

## 只测编译时间

在原生 Linux 上，先加载匹配的 ROS 2 环境。将官方版本和优化版本分别放到独立目录，使用全新的报告目录。在优化版根目录运行以下命令。此模式不会启动控制进程。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/s10_bench.py --baseline ../sdk-stock --candidate . \
  --output ../s10-timings --rounds 3 --jobs 4 --platform arm
```

程序对两个版本使用相同的临时目录路径、编译器、Unix Makefiles 和并行度。每次全量前都清空工作副本，从 src/drdds 和 src/S10_sdk_deploy 两个包开始，禁止 ccache。系统页缓存正常保留。全量和增量均用官方命令，从启动 colcon 到安装完成计时。

```bash
colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=arm
```

增量测试保持各自的构建目录，只在临时副本中调整 kp 和 kd。腿部 kp 从 80 改到 81，轮部 kp 仍为 0。腿部 kd 从 2 改到 2.1，轮部从 0.8 改到 0.85。测试脚本核对安装程序的 SHA-256 和重编对象。构建日志中的参数差异、编译选项和时间记录可分别查看 .diff、.flags.json、summary.json。保留副本带有测试增益和临时路径，不能直接部署。

## 构建方式和适用范围

- 官方命令仍按 drdds、s10_sdk_deploy 两包顺序执行。Jazzy 下同时看到两个源码包、明确指定平台、原生 Release 和 Unix Makefiles 时，默认在 drdds 的构建目录中配置 SDK 目标。控制器、手柄、ROS 节点与执行器、消息生成共用同一组 Make 并行任务。节点及执行器位于 `components/transport.cpp`，可以在 C++ 消息头生成前编译。硬件接口和回调适配器仍等待本次生成的头文件。s10_sdk_deploy 驱动 rl_deploy 目标，检查依赖、编译增益、链接并安装。计时必须覆盖两包，单看第二包会低估总耗时。
- ARM64 原生 Jazzy、CMake 3.28 及以上、Unix Makefiles 和默认参数下，控制器、手柄和接口库能与 ROS 配置并行。外层和内层 Make 共用同一个 jobserver。内层生成文件位于 `build/drdds/ros/`，安装位置保持不变。内外层均从本轮源码生成目标，没有预置目标文件。自定义工具链、显式指定其他编译配置或旧版 CMake 会走常规配置路径。切换构建参数或更改安装前缀时请使用全新工作区。排查问题时，独立目标位于 `build/drdds/s10_stage/`，通信和链接目标位于 `build/drdds/ros/s10_stage/`。
- 原生并行构建在 ROS 配置期间使用 ament 自带脚本解析两个 package.xml 文件。解析结果先写入临时文件，再原子重命名。脚本、解释器或输入不匹配时沿用常规解析路径。独立构建会检查清单和脚本是否变动，必要时重新解析。Jazzy 原生系统 Python 通过 sysconfig 提供开发头文件和库的路径。只有满足检测条件时才复用 NumPy 头文件和版本信息。
- 构建从源代码开始。原生并行构建将接口描述、C++、C 和类型支持交由同一个 Python 进程按依赖顺序调用原版 ROSIDL 生成器。命令签名不匹配时保留分开执行的规则。Lark 1.1.9 的语法树仅在构建目录内保存，按语法和原文匹配。EmPy 3.3.4 的模板令牌和编译结果仅在生成进程内复用。Make 用每批一个时间戳和输出完整性检查跟踪生成任务。生成库采用 CMake Unity Build，保留各共享库、消息类型支持和 Python 扩展。系统安装的 ROS 文件保持原状。
- 默认增益位于 `src/S10_sdk_deploy/run_policy/policy_gains.cpp`，保留关节顺序、增益渐变和 ONNX 推理。改参只重编该文件并重新链接。强制刷新安装程序，处理同一秒内重链接导致安装器误判文件已是最新的问题。
- 键盘用六个固定槽位记录方向键与最近输入时间，保留 500 毫秒松键判断。关节顺序在初始化时通过名称逆向查找，重名时保留最后一个匹配项。关节运算和策略推理沿用原有库。
- 手柄协议和控制器分开编译。随附的 nlohmann JSON 3.11.3 使用严格模式的 SAX 解析器，其他版本使用公开的 `json::sax_parse`。保留原游戏手柄库源码、Eigen、ONNX Runtime 和策略模型。内部解析 API 随库升级可能发生变化。
- rclcpp 28.1.23 至 29 之前默认共用 `SubscriptionBase` 和 `PublisherBase` 派生类，保持 ROS 消息类型、话题、原 QoS、节点及执行器。这个路径针对 SDK 默认的进程间通信。进程内通信、主题统计及不同版本的借用消息管理需要单独复核。使用这些选项时可关闭该路径。
- 实测环境为 ARM64、Ubuntu 24.04、ROS 2 Jazzy、GCC 13 和 CMake 3.28。其他 ROS 2 版本、交叉编译和其他中间件尚未做等价验证。使用不同平台、工具链或构建参数时请在新工作区复测，避免复用旧的 CMake 配置。

### 排查兼容问题

下面四个 CMake 开关写在 `--cmake-args` 后面。关闭这四项后仍保留独立增益文件和 SDK 源码拆分。

| 参数 | 作用 |
|---|---|
| `-DS10_PIPELINE=OFF` | 停用先编控制器并同时配置 ROS 的步骤，回到由同一个 CMake 工程管理所有目标 |
| `-DS10_OVERLAP=OFF` | 两包独立配置和编译，适合单独构建 drdds 或采用自定义工作区布局 |
| `-DS10_COMPACT_ROS=OFF` | 恢复 rclcpp 的标准类型化发布与订阅模板 |
| `-DDRDDS_FAST_BUILD=OFF` | 使用常规 ROSIDL 生成与编译流程 |

## 复核结果

每轮用候选版耗时除以同轮原版耗时。报告分别给出全量 4.38 秒的达标次数和配对比例。按[悬赏第 2 题](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)的比例，全量不超过 20%，增量不超过 10%。本地报告按所有轮次均满足上限判断。表中全量 15%、增量 5% 是额外的内部优化目标。

每轮配对计时结束后，脚本从实际安装的候选版 ELF 读取修改后的增益，核对文件哈希。构建时的编译选项、对象文件和修改记录位于 `builds/round-*.flags.json`、`*.objects.json` 和 `*.diff`。并行构建时还应查看 `build/drdds/s10_stage` 下的 SDK 编译规则。

功能测试在计时外重新构建。两版仅在功能比对阶段固定 Python 哈希种子为 42，以便比较生成的 C、C++、Python、Rust 文件、IDL 和类型描述。分别核对安装路径、动态库导出、序列化、手柄协议、四组策略推理、键盘和 DDS 话题。隔离容器只发送模拟传感器数据。切勿把测试增益或临时构建产物用于真实机器人。

同一台 S10 上的计时、实际传感器和手柄、执行器行为及主办方对实现的认可，仍需由云深处复核。

## 单独验证构建依赖

在已加载 Jazzy 的 Linux 环境中，可于计时结束后运行以下脚本。它在临时副本里检查无变化重建、丢失文件恢复、仅编译 SDK、单独修改传输层、修改两个包的版本、删除清单中间文件，以及修改消息定义后的更新行为。不会启动控制程序。

```bash
bash tools/s10_check/rebuild.sh
```

## 连续二十次全量测试

在 ARM64 主机上用新容器单独测试连续编译，可直接运行下面的命令。此模式不先编译原始版，也不执行功能检查。查看输出目录下的 `continuous/summary.json` 获取逐轮记录。

```bash
bash tools/reproduce_s10.sh --repeat-only
```

如果已经加载 ARM64 Linux 的 Jazzy 环境，也可以直接运行下方 Python 脚本。脚本连续二十次创建空工作区，每次编译并安装完整的两包，逐轮核对 SDK 的 Release 选项、目标文件和安装结果。记录见 `continuous/summary.json` 与同目录的各轮日志。该组只测优化版，无额外空闲间隔，单独报告，不参与原版配对比例统计。

```bash
python3 tools/s10_repeat.py ../s10-repeat --runs 20
```


可选的 `--same-source` 模式只复制一次源码，保留源文件的路径、大小、节点号和时间戳快照。每轮核对源码未变化，移除 build、install 和 log，下一轮构建前检查工作区只剩 src。该模式用于排查源码复制造成的磁盘写入，单独统计。

## 怎样定位慢轮次

`summary.json` 中每轮有一条运行记录。`seconds` 从启动 colcon 到两包安装结束。判定用未舍入的秒数，只有 `all_at_most_4_38` 为真时，该组才全数达标。P95 取升序第 ⌈0.95 × 轮数⌉ 个样本。各项资源采样在计时区间外读取，连续两轮之间不主动等待。

- `metrics.cpu_seconds` 是子进程用户态和内核态用时总和，`average_cores` 是它除以全量秒数的结果。虚拟机报告的 CPU 时间也会受宿主机影响。
- Linux cgroup v2 可用时记录 `cpu_some_us`、`io_some_us`、`memory_some_us` 与 `throttled_usec`，单位为微秒。前三项为至少一个任务被阻塞的累计时间差，后一项为配额限流时间差。各项会互相重叠。计数器按控制组统计，共享同一组的其他任务也会被计入。
- 对照 `clean-N/drdds/streams.log` 和 `clean-N/s10_sdk_deploy/streams.log`。先看控制器、手柄、传输层和消息通道是否一起变慢，再核对 `clean-N.flags.json`、`clean-N.objects.json` 和编译日志。并行阶段有重叠，不能直接相加。
- 仅凭 Linux 容器计数无法判断宿主机降频或具体进程。独立测量和长时间编译后的测量应分开报告。机器在目标工作负载下的结果决定是否有足够余量。

## 编译和运行时的改动

默认 ARM64 并行路径的两个 CMake 项目使用同一份本轮生成的 C++ 编译器探测结果。指定其他工具链、显式设置 CXX 或找不到外层结果时，内层按常规路径检测。两个包的清单仍由 ament 解析，各自原子写入，共用一次 Python 启动。合并的 ROSIDL 生成器按输入路径复用本轮已解析的定义，每个后端拿到独立副本。生成头文件并检查完整性后，消息通道就可以编译。Python 扩展依赖的目标也提前进入 Make 队列。构建依然生成全部接口及各类型支持库。

在这条路径上，GNU C++ 使用 `-pipe` 将汇编输入通过管道传递，并使用 `-ftrack-macro-expansion=0` 减少宏位置跟踪。编译错误中宏展开栈的信息会减少。排查宏问题时可用 `-DS10_PIPELINE=OFF`。SDK 仍使用 `-O3 -DNDEBUG -fPIC`。

手柄输入继续严格解析 JSON。输出只有五种固定的 ASCII 状态，Type 和 Command 必须是整数，时间戳使用线程安全的本地时间转换。测试使用原通用 JSON 写入器重建预期字节并单独检查时间格式。控制策略用 ONNX Runtime 的单输入、单输出缓冲区重载，结果在张量释放前复制到 Eigen 向量。57 项观测和关节索引顺序、模型、增益数值、矩阵运算及控制逻辑保持原样。

## V6 持续负载优化

- 原生 ARM64 并行构建只在 ROS 模块文件的 SHA-256 与已验证版本相符时启用对应的局部优化。绝对 IDL 路径交给 CMake 的路径规范化函数处理。每份生成器参数先在内存拼接，再一次写入。生成接口后重新加载原规则，系统文件保持原样。模块版本不匹配时使用原规则。
- 合并的接口生成器完成后，Python 生成任务即可排队。Python 扩展的编译和链接仍跟踪对应的 C 库。Python 包元数据在生成器共享库就绪后再生成，与三个扩展错开长任务。GNU 工具链对八个合并编译的 ROS 目标使用 `-pipe`。内层 CMake 安装默认省略逐文件进度，仍会执行安装、写入清单并报告错误。
- 在默认原生构建中，GCC 找到 GNU gold 且没有指定链接器类型或 LDFLAGS 时，仅为 `rl_deploy` 使用 `-fuse-ld=gold`。系统没有 gold 时保持默认链接方式。可用 `-DS10_PIPELINE=OFF` 关闭这条优化路径。
- 每个手柄数据包都单独解析。解析器校验整份 JSON，只保留控制逻辑读取的字段，保留重复键覆盖、数值类型和按键列表的错误处理。语法错误与异常数据仍由原有代码处理。仅手柄编译单元关闭 JSON 的流和文件系统适配器。原地解包使用 `std::memmove` 处理输入和输出区域重叠，离线测试覆盖同一缓冲区的 128 字节正文。
- Jazzy 的简化 ROS 通信路径直接使用实际消息的结构体头文件和 ROSIDL C++ 类型支持，省去未使用的构造器和 YAML 转换模板。发布选项的转换放在已加载 rclcpp 头文件的传输模块，发布消息仍为 JointsDataCmd。关闭 `S10_COMPACT_ROS` 后走普通的 rclcpp 发布订阅路径。
- 站立、趴下和阻尼状态的重复关节向量用相同的四元素布局填入 16 个关节，避免重复实例化 Eigen 的向量拼接和复制表达式。左右和前后腿的符号处理、轮部增益和限位检查保持原样。

## 长负载复测

在 ARM64 环境执行下列命令。每轮原版和候选版都做全量构建与调整增益后的增量构建。三轮结束后紧接着做 20 次全量构建，每次使用全新工作区。零等待仅去掉额外休息时间，工作区的复制、校验和清理仍然执行。结果在 continuous/summary.json 中，以未舍入的秒数判断是否全部不超过 4.38 秒。

```bash
ROUNDS=3 JOBS=4 REST_SECONDS=0 REPEAT_RUNS=20 bash tools/reproduce_s10.sh
```

### 六路并行补充组

在有足够 CPU 核心的 ARM64 主机上，可显式指定其他并行度和连续测试次数。以下命令让原版、候选版和连续测试全部使用六路并行。四路仍是默认设置。不同并行度的记录分别报告。

```bash
ROUNDS=3 JOBS=6 REST_SECONDS=0 REPEAT_RUNS=20 bash tools/reproduce_s10.sh
```

在已加载 Jazzy 的 Linux 环境中，单独测连续组时也可用 `python3 tools/s10_repeat.py ../repeat-six --jobs 6 --runs 20`。完整流程在非默认并行度下需显式设置 REPEAT_RUNS 正整数才会追加连续组。

## 同机 CPU 对照

要比较 V5 与 V6 的 CPU 耗时，请在已加载 Jazzy 的 ARM64 Linux 环境中准备两个独立源码目录，在 V6 仓库根目录执行以下命令。第二个目录需包含上版的 src/drdds 和 src/S10_sdk_deploy。

```bash
python3 tools/s10_repeat.py ../ab-results --compare-with ../sdk-v5 --runs 16
```

每四轮按 V5、V6、V6、V5 的顺序交替，两版分别重建八次。每轮都使用同一临时路径内的新工作区。结果在 summary.json 的 comparison 下按版本汇总，reference 为 V5，candidate 为 V6。此试验只用于同机对照，不计入连续二十次验收。独立连续测试还报告 median_cpu_seconds 和 at_most_3_8。CPU 秒反映操作系统计费的运行时间，受频率及负载影响，不能直接换算为指令数。

修改 SDK 的 package.xml 时，外层同步两份解析结果。内层只跟踪 drdds 的清单、解析器和解释器，使用本轮的独立清单副本，避免无关的 ROSIDL 重新生成。修改 drdds 自身的版本仍会重新配置并可能触发接口生成。增量回归脚本还核查单改 SDK 版本时既不重编对象，也不触发 ROSIDL 生成。
