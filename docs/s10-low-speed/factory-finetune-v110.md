# Factory weight fine-tuning v110

The optional model is `src/S10_sdk_deploy/policy/low_speed_factory_v110.onnx`.
SHA256: `cd0572137bf303f977f9547190b217873726860aa72acf87a08018226dad4497`.

It restores and fine-tunes the factory MLP weights, with nine initially zero phase/heading columns. A small reference-eligibility model uses the existing SDK57 observation and measured torques to retain factory stabilization at unsupported starts. Commands and phase are excluded from this eligibility decision. No simulator velocity, terrain identity, height map or contact sensor enters deployment inference; contact forces are supervised training labels only.

The existing runner already supplies all76 observations and reads recovery metadata. This addition changes the optional model and tests, and requires no runner interface change. `policy/policy.onnx` remains the original default model; v59 is also retained. Select the new filename explicitly using the existing policy selection procedure.

| Input | Contract |
|---|---|
| 0–56 | Existing SDK observation/order/scales |
| 57–59 | Phase, startup/recovery blend, relative heading |
| 60–75 | Actual measured motor torque, policy order, divided by50; now consumed by the eligibility model |
| Output | Existing16 actions, scales and PD interface |

## Validation

The companion [training PR](https://github.com/DeepRoboticsLab/rl_training/pull/46) provides exact weights, source, checkpoints, conditions, raw evidence and CPU reproduction.

- 103 fresh lateral conditions and another33 conditions per axis: all candidate responses, no falls. The engineering response screen is requested-axis mean above0.01 SI; it is not an official tracking-error tolerance.
- 300 matched official terrain cases: retains all73 original crossings, adds74, and introduces no new failed case. Both original and candidate have the same one existing failure.
- 1ms physics, abrupt140s commands and600s eccentric3kg repeated pushes: no candidate falls.
- The existing runner with this model passed600-frame x86 ORT1.22.0 comparison: original57 mapping difference0; Python/native target maximum error1.242e-7.
- Re-export from the supplied inference checkpoint produces the exact tested ONNX bytes; an isolated CPU environment reproduces the loaded lateral trace exactly without PyTorch or Isaac.

Run the native offline harness from the repository root:

```bash
bash src/S10_sdk_deploy/tests/phase_policy/build_check.sh
```

The harness defaults to v110 and includes a0.36-rad tilt pulse that exceeds both v59 and v110 recovery thresholds. Pass the v59 filename as its first argument to test the older model. It sends no robot, ROS or DDS commands.

Some individual motor RMS values remain higher, and transition-target P99 steps are not uniformly improved. Torque proxies do not measure temperature. True motor temperature, gait appearance, obstacle performance, ARM and official acceptance remain pending. This is a simulation-first submission, not a claim of completed official acceptance.

[Full raw evidence](https://github.com/maxwelllls/rl_training/tree/evidence/s10-factory-finetune-v110) · [Detailed report and reproduction](https://github.com/maxwelllls/rl_training/tree/s10-low-speed-bounty-01-v59/experiments/s10_low_speed/factory_finetune)
