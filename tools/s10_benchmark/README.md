# S10 build and simulation checks

This benchmark compares [the original S10 workspace](https://github.com/DeepRoboticsLab/sdk_deploy/commit/aebe93a7db39ecfec01af40ba269b8456b733d94) with the committed changes under `src/S10_sdk_deploy` and `src/drdds`. It tests the two [S10 task 2](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337) scenarios. Run only in simulation. No physical robot is needed.

## Building on Linux

Use native x86_64 Linux, ROS 2 Humble installed in `/opt/ros/humble`, the default Fast DDS generators, EmPy 3.3.4, GNU Make, GCC 11, CMake 3.22 and Bash with flock. Start from a fresh workspace with no ROS overlay. From the repository root run

```bash
source /opt/ros/humble/setup.bash
bash src/S10_sdk_deploy/build-s10.sh 6
```

The argument sets the total job budget. Six jobs means three jobs compiling independent controller objects while three build the interface package, ROS-dependent objects and final link. Eight jobs uses four in each group. The gain constants in [s10_gains.cpp](../../src/S10_sdk_deploy/run_policy/s10_gains.cpp) are linked into the executable. Run the same command after editing them. Use a separate clean workspace for the ordinary colcon path because CMake retains the build options.

The first run uses colcon to discover the two packages, build and install them and generate shell hooks. After a successful build, the script records checksums of the configuration and workspace metadata in `build/front/colcon.sha256`. In a matching workspace, CMake checks the full dependency graph, including message and source lists, without repeating colcon discovery and initialization for a gain change.

On a rebuild, the SDK packaging check uses the workers freed by the front objects while drdds finishes linking. The script waits for both groups to succeed before installing the controller. Check `build/drdds/s10-build.log` and `build/s10_sdk_deploy/s10-build.log` for the current native rebuild. Colcon logs reflect the last colcon invocation.

A failed attempt invalidates the completion marker. Missing or changed metadata takes the colcon path again. An incompatible or moved CMake cache is rejected. Use a fresh workspace after changing toolchains, ROS overlays or the source location. The build checks that the installed controller is executable and matches the linked bytes, including when consecutive edits have very similar timestamps.

The opt-in drdds build gives GNU Make an early dependency on the controller's transport objects. These can start once the C++ messages exist, while the rest of the language bindings and type support libraries are still building. This does not reserve a worker or guarantee scheduling order. Compare the `drdds__cpp` completion and transport compilation lines in `candidate/streams.log`. The C++ rule also tracks the stock generator executable and the template helper.

During ROS interface generation, Humble repeatedly requests the Python interpreter already found by ament. The [scoped lookup](../../src/drdds/cmake/rosidl/FindPython3.cmake) can reuse that interpreter within the same configure step if the imported target and executable agree. Requests for a version or development files still use CMake's finder. The functional run [checks those cases](check-python.sh) and [tests reconfiguration and recovery from a failed packaging check](check-invalidation.sh).

The pipeline batches stock ROS generators within a process, reuses parsed templates and compiles generated code in batches per library. It depends on the Humble generator layout and current message dependencies. Start fresh after changing generator tooling. It also shares native ROS dispatch code for this controller's default-options node. Its subscribers consume messages synchronously. Custom allocators, retained loaned messages, tracing equivalence, other middleware configurations and other ROS releases are outside the tested scope. The normal colcon build continues to use typed rclcpp wrappers.

## Repeat the comparison

On a Windows host with Git and Docker Desktop in Linux mode, run these commands one at a time in PowerShell from the repository root. Keep the machine idle for comparable timings. The first image build needs network access.

```powershell
.\tools\s10_benchmark\Verify-S10.ps1 -OriginalFirst -Functional
.\tools\s10_benchmark\Verify-S10.ps1
```

The wrapper uses the committed SDK diff and the benchmark scripts from the working directory. It creates a fresh Linux container with loopback only, six CPU equivalents, a 10 GiB memory limit and no host mounts. To test eight compiler jobs on the same six CPUs add `-Jobs 8`. The harness saves the evidence under `tools/s10_benchmark/runs` and removes its temporary container, archive and patch. A timing miss fails the command after saving evidence.

- [pair.sh](pair.sh) times each complete command inside the container. The original uses `colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=x86`. Both sides set the same total job budget, use the SDK release settings for the controller and disable ccache. File caches are not flushed.
- The clean timer begins with sources only. The incremental timer uses that side's own build tree and changes the first joint per leg from kp 80 and kd 2 to 81 and 2.25. The original changes the constructor in `s10_policy_runner.hpp`. The candidate changes only `s10_gains.cpp`. Inspect the command files, logs, object lists, installed executable hashes and ROS manifests.
- [measure.py](measure.py) uses a monotonic clock around each subprocess. The harness unpacks both source trees before either timer starts and waits five seconds before each clean build. The JSON reports include elapsed nanoseconds, child CPU times, major faults and container counters. CPU, I/O and memory pressure are included when the kernel exposes them. These do not measure contention on the Windows host. A fresh build directory does not imply a cold OS file cache.
- [timing.py](timing.py) checks each pair independently against the inclusive 20% clean and 10% incremental thresholds. It uses the JSON nanoseconds when available, checks them against the integer milliseconds in the log and accepts earlier log-only runs at millisecond precision. Run `python -B tools/s10_benchmark/test_timing.py` to check boundary and failure cases. Each build also decodes 22 samples from the other.
- [functional.sh](functional.sh) compares the two policy outputs on identical inputs with the shipped ONNX model. The installed candidate runs against headless MuJoCo with keyboard, local UDP and DDS key inputs. Temporary builds switch input selection, restore the defaults and test active shutdown and entry into lie-down. Additional checks cover packet reassembly, worker failure and rebuilding after a temporary ROS message edit.

The simulations do not establish real-time control behavior, physical safety or target-board speed. A same-robot comparison remains necessary.

For repeated measurements, use both orders at each job count and keep all pairs. Group results by the source patch hash at the top of each log. Do not combine a baseline from one pair with a candidate from another. The policy probe compares both implementations with the same release optimization flags. It is a separate executable. The ROS loopback checks exercise the installed controller.

To score a planned series, pass every pair log and the expected run count to [series.py](series.py). Use the runs from a single SDK patch and one set of build settings. For example, after two runs in opposite orders, from this directory run

```bash
python3 -B series.py --expect 2 runs/FIRST_ID/pair.log runs/SECOND_ID/pair.log
```

The checker requires the per-build JSON measurements and compares the logged environment headers. It rejects missing pairs, repeated start times, mixed patches or settings, and one-sided order. A single timing miss fails the sponsor check. The 85% and 90% clean reductions and 98% gain reduction are additional engineering goals. Only the sponsor thresholds control the result. The tool scores timings only. Check the separate installation, interface and functional logs before making any claim about compatibility. Run `python3 -B -m unittest test_timing test_series` to test both checkers.

After those checks, the disposable test workspace verifies lock contention and a failed compilation. The recovery build links a test entry point to the controller adapters and checks three steering axes, the first battery level and steering reset when the input stops. These checks use synthetic messages in a container with only loopback networking. Never run the probe on a robot.
