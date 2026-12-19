#!/bin/bash
# Run after pair.sh in the same disposable container.
set -eo pipefail
test -f /.dockerenv
test "$(ls /sys/class/net)" = lo
export HOME=/tmp/ros-user ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
export CCACHE_DISABLE=1 MAKEFLAGS=-j4 CMAKE_BUILD_PARALLEL_LEVEL=4
ulimit -c 0
source /opt/ros/humble/setup.bash
cd /tmp/candidate
test ! -e .git
bash /tmp/compare-policy.sh 2>&1 | tee /tmp/evidence/policy.log
bash /tmp/test-modes.sh 81 2.25 2>&1 | tee /tmp/evidence/modes.log
(source install/setup.bash; python3 /tmp/loopback.py 81 2.25 --active-stop) 2>&1 | tee /tmp/evidence/active-edited.log
# Restore the distributed constants and repeat both shutdown paths.
g=src/S10_sdk_deploy/run_policy/s10_gains.cpp
sed -i 's/81.f, 80.f, 80.f/80.f, 80.f, 80.f/;s/2.25f, 2.f, 2.f/2.f, 2.f, 2.f/' "$g"
bash src/S10_sdk_deploy/build-s10.sh "${S10_JOBS:-6}"
bash /tmp/test-shutdown.sh 2>&1 | tee /tmp/evidence/default.log
p=src/S10_sdk_deploy
g++ -std=c++17 -O2 -pthread -I$p/include/types -I$p/interface/network -I$p/third_party/eigen /tmp/frames.cpp -o /tmp/frames
timeout 16 /tmp/frames 2>&1 | tee /tmp/evidence/frames.log
bash /tmp/check-worker.sh 2>&1 | tee /tmp/evidence/worker.log
bash /tmp/check-invalidation.sh
