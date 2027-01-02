# S10 policy checks

Run on native Linux after timing. Use the original, unedited source trees for
`check.py`. For example, from the candidate repository root on ARM64

```bash
python3 tools/s10_check/check.py --baseline /path/to/stock --candidate . --platform arm > policy.json
```

Use `--platform x86` on x86-64. The probe builds in temporary directories with
the bundled Eigen and ONNX Runtime. It uses the same gain edit as
`tools/s10_bench.py`. All four combinations of source version and gain values
load the same policy and process 200 deterministic inputs through the SDK's
`getRobotAction`. The test checks all 16 joints during the first 150 ramp frames
and 50 steady frames, including the wheel gains. It checks finite outputs,
varying steady-state actions, the last-match and missing-name behavior of joint mapping,
agreement between versions, and unchanged
position, velocity, and feed-forward torque under a gain edit. This is an
offline policy test. It does not launch the robot application or test DDS.

For a separate check of the actual optimized executable in a workspace retained
after the timed incremental build, run

```bash
python3 tools/s10_check/elf_gains.py --expect edited /path/to/results/candidate-ws > elf.json
```

For a fresh default build use `--expect default`. You can pass the path to
`rl_deploy` instead of the workspace. This check reads both 16-byte gain
arrays from the unstripped ELF using GNU objdump, compares them with the
expected float32 values, and reports the binary SHA-256 for matching against
the timing log. It never executes the target. Both checks return nonzero on
failure.

## Keyboard and gamepad input

From the repository root on Linux, compile and run this test outside timing.

```bash
sdk=src/S10_sdk_deploy
c++ -std=c++17 -O3 -DNDEBUG -pthread -I"$sdk/include/types" -I"$sdk/include/utils" \
    -I"$sdk/interface/user_command" -I"$sdk/interface/network" -I"$sdk/third_party/eigen" \
    tools/s10_check/gamepad.cpp -o /tmp/s10-gamepad-check
/tmp/s10-gamepad-check
```

The probe tests all 64 combinations of velocity keys, including timeout,
refresh, and unknown keys. It calls `GamepadInterface::ParseData` directly with in-memory payloads.
It checks joystick axes, two key mappings, JSON replies and rejected input.
No socket is opened. The SDK heartbeat thread can print a timeout on exit.
