#!/bin/bash
# Run in a disposable workspace that already has a default-gain S10 build.
set -eo pipefail
test -f /.dockerenv
test "$(ls /sys/class/net)" = lo
test "$PWD" != /tmp && [[ "$PWD" == /tmp/* ]] || exit 2
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
ulimit -c 0
tools=$(dirname "$(realpath "$0")")
for mode in active1 active2 normal; do
    args=()
    if [[ $mode != normal ]]; then args+=(--active-stop); fi
    python3 "$tools/loopback.py" 80 2 "${args[@]}" 2>&1 | tee "$mode.log"
done
