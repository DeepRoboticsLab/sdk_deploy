#!/usr/bin/env bash
# Use a completed --scope workspace run in a container with --network none.
set -eo pipefail
pair=$(realpath "${1:?Pass a workspace/round-N directory}")
scripts=$(cd "$(dirname "$0")/.." && pwd)
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
python3 "$scripts/benchmark/compare_policy.py" "$pair" 2>&1 | tee "$pair/policy.log"
for variant in baseline optimized; do
    (
        cd "$pair/$variant"
        source install/setup.bash
        binary=install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy
        changed=(--kp 81 81 81 0 --kd 2.1 2.1 2.1 0.85)
        ldd "$binary" > libraries.log
        if grep -q 'not found' libraries.log; then
            cat libraries.log
            exit 1
        fi
        python3 "$scripts/benchmark/test_drdds.py" 2>&1 | tee drdds.log
        python3 "$scripts/test_headless.py" --binary ./rl_deploy.default 2>&1 | tee default.log
        python3 "$scripts/test_headless.py" "${changed[@]}" 2>&1 | tee changed.log
        if [[ $variant == optimized ]]; then
            python3 "$scripts/test_headless.py" --dds "${changed[@]}" 2>&1 | tee dds.log
            python3 "$scripts/test_gamepad.py" 2>&1 | tee gamepad.log
        fi
    )
done
