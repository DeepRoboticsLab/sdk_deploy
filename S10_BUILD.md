# S10 SDK 构建优化与复现

本修改保留两个 ROS 包的 `colcon build` 入口。重型头文件的实现移入私有编译单元，`kp/kd` 放入独立的 `policy_gains.cpp`；Unity 分组和 Make 依赖调整减少重复解析与不必要的等待。

没有新增 combined 构建入口，也不使用编译结果缓存、预编译头或降低原优化级别。SDK 保持默认 Release `-O3 -DNDEBUG`；DDS 保持原默认优化级别。宏展开诊断采用编译器默认设置。

## 已验证环境

- RK3588 Linux ARM64，4 个 Cortex-A55 + 4 个 Cortex-A76，约 3.8 GiB RAM。
- GCC 15.3.0、CMake 3.28.4、GNU Make 4.4.1、ROS 2 Humble、Python 3.11.18。
- 同机、相同工具链与 8 路并行；全量测试每轮清理 `build/install/log`，使用同样的操作系统文件缓存条件。

其他 ROS/工具链组合没有本次性能承诺。Unity、批量生成与 CPU 调度均有适用条件；不满足条件时使用对应普通构建路径。

## 构建与增量复现

先进入仓库根目录并激活本机 ROS 环境。下面的 `gcc/g++` 和 `aarch64-linux-gnu-gcc/g++` 应属于同一套原生 ARM 工具链；请记录实际路径与版本。

```bash
export CC="$(command -v gcc)"
export CXX="$(command -v g++)"
export CMAKE_BUILD_PARALLEL_LEVEL=8
export MAKEFLAGS=-j8
export CCACHE_DISABLE=1
export PYTHONNOUSERSITE=1
PYTHON_BIN="$(command -v python3)"
MAKE_BIN="$(command -v make)"

# 只在仓库根目录运行；全量计时前删除本仓库的构建产物。
rm -rf build install log
/usr/bin/time -p colcon build \
  --base-paths src/drdds src/S10_sdk_deploy \
  --packages-up-to s10_sdk_deploy --executor sequential \
  --event-handlers console_direct+ --cmake-args \
  -G 'Unix Makefiles' -DBUILD_PLATFORM=arm -DBUILD_TESTING=OFF \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  "-DPython_EXECUTABLE=$PYTHON_BIN" "-DPython3_EXECUTABLE=$PYTHON_BIN" \
  "-DCMAKE_MAKE_PROGRAM=$MAKE_BIN"
```

增量测试保留 `build/install/log`，将 `src/S10_sdk_deploy/run_policy/policy_gains.cpp` 中腿关节 `kp/kd` 从 `80.0f/2.0f` 改为 `81.0f/2.1f`，轮关节增益保持不变，再执行上面同一条 `colcon build` 命令。记录重编译的对象和安装程序哈希，测试后恢复原值并重新构建。

官方基线固定为 `aebe93a7db39ecfec01af40ba269b8456b733d94`。用同样环境和命令单独测试；其等效增益修改位于 `src/S10_sdk_deploy/run_policy/s10_policy_runner.hpp`，将腿关节 `Vec4f(80, 80, 80, 0.)` / `Vec4f(2, 2, 2, 0.8)` 改为 `81/2.1`，保持轮关节值不变。

分别计算全量与增量的同机比例，交替测量至少三轮，并保留每轮值。全量和增量不能共用基线分母，也不能把跨机器的历史秒数混在一起。

## 保留的构建机制

- 将 `kp/kd` 和主要实现从公共头拆出；修改增益只需重编一个小对象并重新链接。
- 对共享依赖的源码及生成代码进行 Unity 分组，保留生成头和对象的实际依赖。
- 在单次 ROSIDL 生成进程内复用 IDL/模板解析；不跨全量清理复用生成产物。
- FastIDL 只对已核对的 Humble grammar 哈希和 Lark 0.12.0 启用，其他版本及不支持的输入回退原解析器。
- 对默认原生环境复用同一洁净构建内的编译器发现结果；自定义参数和工具链条件不匹配时重新执行普通 CMake 检查。
- 使用允许的较快 ARM CPU 完成配置和长编译任务，保持总并行任务数不变。
- 安装时按内容更新程序，避免同秒、同大小的增量产物被旧安装结果覆盖。

`S10_UNITY_BUILD`、`DRDDS_UNITY_BUILD`、`DRDDS_BATCH_GENERATORS`、`S10_REUSE_WORKSPACE_CHECKS`、`S10_NATIVE_CONFIGURE_SCHEDULING` 和 `S10_NATIVE_COMPILE_SCHEDULING` 可分别关闭，用于定位构建兼容性问题；关闭后性能需要重新测量。

## 验证范围与证据

配套证据包包含实际命令、每轮耗时、编译数据库、等效增益差分、重编对象列表、二进制 SHA256、精简对照和回归记录。历史原始日志单独归档，不作为运行源码提交。

离线回归覆盖生成文件、受检 C ABI、JSON/手柄协议、消息元数据及序列化、旋转和路径运算、默认及修改增益的真实 ONNX 输出。编译及离线回归通过不等于完成 S10 整机运行验收；完整仿真和实机待验事项应在申请材料中明确说明。
