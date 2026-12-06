# S10 low-speed phase policy (bounty 1, v59)

Related task: [S10 response to low-speed commands](https://developer.deeprobotics.cn/community/t/1-20-000-s10/336).

This change adds an optional 76-observation ONNX policy and the runner support it requires. The default `policy/policy.onnx` remains the original 57-observation policy. The new file is `src/S10_sdk_deploy/policy/low_speed_v59.onnx`; its SHA256 is `dfa52f3ee526ec4905ecb6684fbc59962d74ff020763aab55e374ac05b2df7b3`.

The original MLP is frozen. A calibrated forward branch and phase-based lateral/yaw foot trajectories improve response to the three separate positive 0.05 SI commands. v59 reduces fore/aft support displacement, adds small common wheel feedforward and wheel heading feedback, and preserves the desired heading during disturbance recovery. No simulated true base velocity, learned residual or encoder velocity estimator is used by the deployed model.

## Observation and timing contract

| Indices | Meaning |
| --- | --- |
| 0–56 | Original SDK observation, unchanged ordering/scales |
| 57 | Phase in [0,1), advanced at a fixed 0.02 s control period |
| 58 | Smooth phase activation blend |
| 59 | Measured yaw relative to the integrated heading reference, clipped to ±0.5 rad |
| 60–75 | Measured joint torque in policy order, divided by 50; reserved and unused by this final model |

The runner validates the model input shape and reads clock/recovery configuration from ONNX metadata. It supports both `[1,57]` and `[1,76]`. Startup, stop and inactive commands reset phase state. Recovery waits for stable tilt and gyro measurements before blending back in; its heading reference is retained when the model metadata requests it.

The model output has the existing 16-action ordering, scales and PD interface. Stop, pure negative commands and common speeds at or above 0.15 preserve the original policy mapping in the tested regions. This is not a claim to improve negative low-speed response or arbitrary combined commands.

## Command units

`UserCommand` fields are normalized; the policy command observation is in SI units. Send one component at a time, with the others zero:

| Desired SI command | Normalized SDK field |
| --- | --- |
| x = +0.05 m/s | `forward_vel_scale = 0.0333333333` |
| y = +0.05 m/s | `side_vel_scale = 0.1` |
| yaw = +0.05 rad/s | `turnning_vel_scale = 0.0833333333` |

The optional model requires this runner change. Do not load it in an unchanged 57-dimensional runner. On a robot, follow the existing S10 deployment and mode-transition procedure; this submission has not operated a robot or validated ARM deployment.

## Native offline validation

From the repository root, with the existing SDK Eigen/ORT dependencies:

```bash
bash src/S10_sdk_deploy/tests/phase_policy/build_check.sh
```

This compiles an isolated native harness and evaluates 600 synthetic states. It checks that the old 57-dimensional model produces exactly the same joint targets as the original runner snapshot and that the new model's outputs remain finite. The trace includes direct lateral/yaw switching and a recovery tilt pulse. It sends no ROS, DDS or robot commands. `S10_ORT_ROOT` can select a different installed ORT root; `S10_PHASE_BUILD_DIR` selects the build output directory.

Recorded x86 ORT 1.22.0 results are in [evidence](evidence): old-model difference 0, Python/native joint-target maximum error `1.24e-7`, CPU/CUDA/native clock maximum error `7.50e-9`. Full phase/export/training and paired simulation code is supplied in the companion `rl_training` submission.

## Simulation results and limits

The final artifacts passed 81 recorded offline engineering checks, including 333 paired 60-second MuJoCo cases, four 600-second MuJoCo lateral cases, 1 ms physics checks, direct mode switching, CPU/CUDA/JIT/ONNX parity, and paired Isaac load/noise/push tests.

In Isaac, 40 robots with an additional 3 kg, randomized physics, sensor noise and repeated 30 N / 3 Nm disturbances ran for 600 seconds: 100% response, no termination, mean body velocity `[-0.006706, 0.036607, -0.000025]` in m/s, m/s, rad/s. The applied-torque-square integral ratio to the original policy was 0.4921; maximum-joint RMS ratio was 0.6285. Maximum absolute heading error was 0.3666 rad.

The response screen is mean motion above 0.01 in the requested direction with no fall/termination. It is an engineering screen, not an official tracking-error tolerance. Instantaneous velocity oscillation and cross-axis drift remain. Some individual joint RMS values increase, even though total and maximum-joint proxies decrease. Torque is not temperature. Real per-motor temperature, gait appearance, obstacle performance and ARM operation remain for official physical validation; this submission does not claim all official acceptance criteria have passed.

Original upstream baseline: `aebe93a7db39ecfec01af40ba269b8456b733d94`. The original model and test snapshot retain the repository's BSD-3-Clause license.
