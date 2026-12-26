# S10 low-speed response experiment

[Open challenge 1](https://developer.deeprobotics.cn/community/t/1-20-000-s10/336)
asks for positive motion on each axis in isolation. This experiment keeps
the shipped ONNX weights and PD gains. It is disabled by default. It has
only been tested in simulation.

## What changes

The assist acts after the existing user-command scaling and the 150-tick
warmup. At low forward speed it compensates for rolling bias. For a slow
side step, diagonal leg pairs alternate flexion with a quarter-cycle hip sweep.
A smaller alternating flexion helps overcome static friction in a slow turn.
Hip offsets trim the distribution of support loads. The constants were tuned
on the bundled flat-ground model by comparing displacement, heading drift and
mean squared joint torques. They are empirical and specific to the S10.

The assist blends in over about 0.34 s. On a stop request the policy command
correction ceases immediately. The leg offsets fade over at most 17 policy
ticks. New mixed, high-speed and reverse commands from rest run unchanged.
The residual leaves wheel targets, the policy history and gains untouched.
The underlying policy still controls wheel velocity. The residual cannot
extend an out-of-range joint target further beyond the SDK position limits.

## Reproduce without a robot

The run in [results.csv](results.csv) used Linux aarch64, Ubuntu 22.04, GCC 11,
Python 3.10, the bundled ONNX Runtime 1.22.0 and the unmodified policy at
commit `603206852b92bdc9c7214ce55c9b5b28efe434b5`.
Start at the repository root. No ROS, display or hardware connection is
needed for the headless comparison.

```bash
cd src/S10_sdk_deploy
out=$(mktemp -d)
python3 -m venv "$out/venv"
"$out/venv/bin/pip" install numpy==2.2.6 mujoco==3.17.0
c++ -std=c++17 -Irun_policy scripts/low_speed/check.cpp -o "$out/check"
"$out/check"
bash scripts/low_speed/build.sh "$out"
"$out/venv/bin/python" scripts/low_speed/compare.py "$out" --extended > "$out/results.csv"
cat "$out/results.csv"
```

The two shared libraries compile the SDK's S10PolicyRunner with assistance
off and on. Each episode starts from the same upright pose in S10.xml.
It includes 4 s of settling, 10 s of constant command and 2 s of zero
command. Policy updates run at 50 Hz and joint PD at 1 kHz. The harness
uses the simulated body rotation, body angular velocity and joint readings
directly. It bypasses the stand-up state, user input devices, DDS transport
and scheduling jitter. The raw command tests supply 0.05 before SDK scaling.
The other tests undo the 1.5, 0.5 and 0.6 factors at the input to request
0.05 at the original policy boundary. Extended runs test 30 s and scale
sliding friction by 0.9 and 1.1. All use the same weights.

## Measurements

Distances are net world-axis changes from the start of the command.
Yaw is in radians. The two load columns in the CSV are the mean over
all actuators and the maximum over individual actuators of the time mean
of squared actuator torque. They are load proxies, not temperatures.

| Isolated request | Stock change | Assisted change | Stock max joint mean torque² | Assisted max joint mean torque² |
|---|---:|---:|---:|---:|
| Forward 0.05 m/s | 0.117 m | 0.490 m | 32.67 | 30.06 |
| Left 0.05 m/s | 0.004 m | 0.353 m | 33.29 | 29.31 |
| Positive yaw 0.05 rad/s | −0.048 rad | 0.499 rad | 36.15 | 29.23 |

Both modes cross a 5 cm box at the same forward command. Their measured
values match for the obstacle, rest and mixed-command cases. These are
limited regressions. The stock model drifts at rest. The assisted turn
also moves about 12 cm left over 10 s. Lateral stepping increases roll/pitch
rate RMS from 0.001 to 0.155 rad/s compared with the almost stationary
baseline. Net travel over the two seconds after releasing the lateral
command is 6 cm. At 30 s, the lateral run has −0.378 rad of heading drift.
Positive displacement does not imply accurate speed tracking.

## Integration check

In a separate ROS 2 Humble workspace at the repository root, with ROS sourced,
the following command builds the optional mode.

```bash
colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=arm -DS10_LOW_SPEED_ASSIST=ON
```

Set the option to OFF to restore the original path. Before considering
hardware use, the project team still needs to verify joint travel, stopping,
direction, full obstacle coverage, gait quality and per-joint temperature
under matched conditions. No physical robot was controlled in this test.
