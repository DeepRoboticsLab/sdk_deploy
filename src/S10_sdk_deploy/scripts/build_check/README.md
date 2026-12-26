# Reproducing the S10 build comparison

[Open bounty 2](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337)
asks for at most 20% of the clean time and 10% of the gain-edit time on the
same robot. Numbers here cover an ARM64 Linux VM only. The full-build time is
sensitive to host load. Please repeat both cases on the robot.

## What changes

- Colcon can start the ROS-independent `s10_control` library and `drdds`
  together. The final `s10_sdk_deploy` package links the library, the ROS
  adapter and `s10_gains.cpp`. Gain edits go directly into the executable,
  avoiding a dependency on installed archive timestamps.
- The existing typed ROS messages are taken and published with RCL and a
  single wait set. This avoids a separate rclcpp template instantiation for
  every subscription. Topics, sensor reliability/depth, joint order and
  control words are retained. The adapter handles SIGINT and SIGTERM and
  checks for shutdown during initial feedback. It does not provide rclcpp's
  implicit parameter services. No SDK control code uses those services.
- Gamepad messages use the distribution's JsonCpp library. Standard
  steering and key messages are tested. Malformed JSON may be rejected
  differently. The model and the default gains are unchanged.
- On Humble, CMake groups compatible ROSIDL sources. For C++ introspection,
  nested message specializations are compiled first. The optional generator
  launcher reuses EmPy 3.3.4 tokens inside one process and uses Lark's LALR
  parser with fallback. It does not store generated code between builds or
  change installed Python files. To isolate generator issues use
  `-DDRDDS_FAST_IDL=OFF`. New message types require rechecking the
  introspection order and comparing the generated sources.

## Test environment and scope

Ubuntu 22.04.5 ARM64 under Lima, 4 vCPUs, 4 GiB RAM, ROS 2 Humble,
GCC 11.4.0, CMake 3.22.1, Unix Makefiles, colcon-core 0.21.3, Python
3.10.12, EmPy 3.3.4, Lark 1.1.1, JsonCpp 1.9.5. Both builds use the
same ARM compiler toolchain and the controller uses Release, -O3, -DNDEBUG
and -fPIC. Both allow two colcon workers and two Make jobs per package.
The baseline package graph serializes the two packages. The new graph
can use both workers simultaneously, up to four compiler jobs. These
are not measurements with a global limit of two running compiler processes.

Each clean workspace starts with source only. No ccache, prebuilt SDK,
precompiled headers, reused build directories or installed workspace
overlays. The OS page cache is retained. Timings include colcon startup,
configuration, compilation, linkage and installation through process exit.
Both incremental runs edit the first three gains per leg from 80/2 to
81/2.1. The wheel stays at 0/0.8. Allow one second for file timestamp
resolution between runs, outside the timer. Do not use changed gains for
robot motion.

## Reproduction

Use a fresh disposable Ubuntu account with ROS 2 Humble, build-essential,
cmake, python3-colcon-common-extensions, ros-humble-rclcpp, ros-humble-rcl,
ros-humble-rosidl-default-generators, ros-humble-sensor-msgs,
ros-humble-rmw-fastrtps-cpp, ros-humble-rclpy and libjsoncpp-dev. In a
shell with no other ROS overlays, start at the root of this revision.
The scripts create directories under the test account's home. Use new
directory names on repeat runs. The benchmark edits its own copies only.

```bash
base=603206852b92bdc9c7214ce55c9b5b28efe434b5
mkdir "$HOME/orig" "$HOME/candidate"
git archive "$base" src/drdds src/S10_sdk_deploy | tar xf - -C "$HOME/orig"
git archive HEAD src/drdds src/S10_sdk_deploy | tar xf - -C "$HOME/candidate"
cp src/S10_sdk_deploy/scripts/build_check/*.{sh,cpp,py} "$HOME/"
cd "$HOME"
bash runpairs.sh optA refA refB optB optC refC refD optD optE refE
python3 cmp.py refA optA
```

Each timed command is equivalent to the following.

```bash
source /opt/ros/humble/setup.bash
export CCACHE_DISABLE=1 MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 PYTHONHASHSEED=123
colcon build --parallel-workers 2 --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=arm
```

Run the following only inside a **disconnected simulation VM**. There
must be no connection to a robot or DDS bridge. The node publishes joint
commands even at startup. The test uses domain 114 on localhost, generates
synthetic feedback, starts the installed executable and verifies output and
shutdown. It also links the actual edited gain object into an ONNX policy
test, checks all 16 gain pairs after 151 steps, and exercises gamepad
parsing without opening a UDP connection.

```bash
cd "$HOME"
bash testpair.sh optA
```

The test sends no valid mode-switch request to the running robot node.
The gamepad unit test runs in a separate process and has no subsequent
heartbeat traffic, so a heartbeat timeout at teardown is expected.
The smoke test is a startup and traffic check, not a gait validation.
Hardware checks still needed include loop timing and jitter, DDS feedback
and battery status, real gamepad and keyboard exit, command modes, behavior
under loss of feedback and comparison on the same S10. Keep default gains
for deployment.

## Measurements

All five pairs are included. Times in seconds use a monotonic clock.
A ran shortly after VM startup with other work on the host. D and E
ran with the unrelated VM build suspended. Host workload and filesystem
cache state still vary. The measurements do not establish an isolated
effect of order or of any one code change.

| Pair | First | Clean reference | Clean candidate | Ratio | Edit reference | Edit candidate | Ratio |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A | optimized | 49.249111 | 15.903970 | 32.293% | 34.247669 | 0.714590 | 2.087% |
| B | reference | 39.708309 | 6.757333 | 17.017% | 22.252499 | 0.570235 | 2.563% |
| C | optimized | 38.937713 | 9.126225 | 23.438% | 21.575039 | 0.539987 | 2.503% |
| D | reference | 72.786927 | 7.142164 | 9.812% | 29.869048 | 0.581263 | 1.946% |
| E | optimized | 35.091002 | 8.509965 | 24.251% | 20.017913 | 0.548004 | 2.738% |

The clean target was reached in 2/5 pairs. The median paired ratio was 23.438%.

The incremental target was reached in 5/5 pairs. The median paired ratio was 2.503%.

See [timings.csv](results/timings.csv) and [per-package logs](results).
The logs retain the build progress lines, including object names, link steps
and completed targets. The original includes a rebuild of `main.cpp`.
The candidate rebuilds only `s10_gains.cpp` and relinks. The generated
Fast RTPS C++ unity unit produces redundant-declaration warnings on GCC 11.
The source comparison found 501 matching generated files and zero differences
(excludes compiled shared objects and Python bytecode). Run `cmp.py` again
when changing IDL, generators or ROS versions.

The regression logs show the 16 resulting gain pairs. The smoke logs
contain selected startup and shutdown messages and the test summary.
Local paths have been abbreviated. No robot was connected.
