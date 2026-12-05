# S10 build optimization — bounty 02

This change addresses [DeepRobotics open-source bounty 02](https://developer.deeprobotics.cn/community/t/2-10-000-s10-sdk/337): clean full build at most 20% of baseline A, and an equivalent kp/kd edit at most 10% of baseline B.

## Build

From the repository root, with the ROS underlay activated and CMake/Ninja available:

```bash
python3 build_sdk.py --platform x86 --jobs 8
source install/setup.bash
ros2 run s10_sdk_deploy rl_deploy
```

The combined entry builds and installs both `drdds` and `s10_sdk_deploy`, including all existing message/service language and typesupport targets. Standard `colcon` builds remain supported. For a native ARM toolchain use `--platform arm`; this option does not configure cross-compilation. CMake >= 3.27 is recommended for the dependency optimization; older CMake performance needs separate measurement.

Edit `src/S10_sdk_deploy/run_policy/policy_gains.cpp` to change policy kp/kd, then rerun the build command. Default leg gains remain 80/2 and wheel gains 0/0.8.

## Measured results

Three interleaved rounds on the same x86-64 cloud host, Release `-O3 -DNDEBUG`, Ninja, 8 jobs, identical toolchain and warm filesystem-cache conditions. Each full build removes build/install/log and regenerates messages within the timed operation. No compiler-result cache or prebuilt PCH is reused.

| Scenario | Baseline median | Optimized median | Bounty ceiling | Speedup |
| --- | ---: | ---: | ---: | ---: |
| Clean full build | 48.106 s | 8.644 s | 9.621 s | 5.57x |
| Equivalent kp/kd incremental build | 36.434 s | 0.247 s | 3.643 s | 147.51x |

Baseline entry: colcon. Optimized entry: `build_sdk.py`. Both include configuration, generation, compilation, linking and installation. The optimized source also passes a separate standard-colcon clean build (12.153 s); that compatibility run is not included in the combined-entry figures.

The cloud results meet both numerical thresholds. S10 native ARM/Foxy builds, on-robot timing, motion and real-time behavior remain to be validated; this is a simulation/offline submission, not a claim of final bounty acceptance.

## Review and reproduce

- [Detailed results and limitations](RESULTS.zh-CN.md)
- [Environment, build, run and reproduction instructions](REPRODUCE.zh-CN.md)
- [Machine-readable three-round summary](summary.json)
- [Readable reproduction materials](reproduction/): benchmark and validation source scripts, per-round build logs/records, compiler profiles, environment versions, policy output CSVs and a per-file SHA-256 manifest. Copy this directory to a separate working directory, then follow its `REPRODUCE.md`; the scripts expect their baseline/candidate workspaces beside them. Reproduction scripts regenerate complete compile databases and configuration snapshots. The original report describes the full archival bundle; this PR includes its scripts and key evidence as reviewable text rather than a binary attachment.

Validation covers 473 identical generated files, 22 populated message/request/response round trips, C++ introspection metadata, 85 gamepad protocol differential cases, 64,000 identical policy control values, keyboard/DDS MuJoCo runs and typed ROS transport message ownership. Both original and optimized transports received all 800 messages in the 200 Hz observation run. Cloud P99 latency was higher for the optimized sample (35.413 ms vs 9.114 ms); real-time non-regression is not established by this run and must be checked on the target system.

The original measured revision is `aebe93a7db39ecfec01af40ba269b8456b733d94`. The production-code patch in `reproduction/task02.patch` is exactly the source used for the reported measurements; the accompanying documentation commit only adds submission materials.
