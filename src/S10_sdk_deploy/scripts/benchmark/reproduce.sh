#!/usr/bin/env bash
# Run inside a fresh Ubuntu 22.04 / ROS 2 Humble container, from the repo root.
set -eo pipefail
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1
here=src/S10_sdk_deploy/scripts/benchmark
output=${1:-artifacts/s10-$(date +%Y%m%d-%H%M%S)}
mkdir -p artifacts
touch artifacts/COLCON_IGNORE
mkdir "$output"
jobs=${JOBS:-6}
python3 "$here/build.py" "$output/workspace" --scope workspace --jobs "$jobs"
pair="$output/workspace/round-1"
(
    drdds=$(realpath "$pair/baseline/install/drdds")
    source "$drdds/share/drdds/local_setup.bash"
    export CMAKE_PREFIX_PATH="$drdds:${CMAKE_PREFIX_PATH:-/opt/ros/humble}"
    python3 "$here/build.py" "$output/sdk" --scope sdk --jobs "$jobs" --rounds "${ROUNDS:-3}"
)
export PYTHONPATH="${S10_SIM_PATH:-/opt/s10-sim}:$PYTHONPATH"
bash "$here/verify.sh" "$pair"
