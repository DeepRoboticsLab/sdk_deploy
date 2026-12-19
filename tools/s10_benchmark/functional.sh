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
bash /tmp/check-python.sh 2>&1 | tee /tmp/evidence/find-python.log
bash /tmp/check-invalidation.sh
# Use the actual adapter objects and a test-only entry point for values the
# installed controller does not print. This is the final disposable rebuild.
test "$PWD" = /tmp/candidate
(
  exec 8>build/front/run.lock
  flock -n 8
  if bash src/S10_sdk_deploy/build-s10.sh 3 > /tmp/evidence/lock.log 2>&1; then exit 1; fi
  grep -F 'Another S10 build is active' /tmp/evidence/lock.log
)
echo '#error S10_expected_compile_failure' > src/S10_sdk_deploy/main.cpp
status=0
timeout 30 bash src/S10_sdk_deploy/build-s10.sh 3 > /tmp/evidence/failure.log 2>&1 || status=$?
test "$status" -gt 0 && test "$status" -lt 124 || exit 1
grep -F 'S10_expected_compile_failure' /tmp/evidence/failure.log
test -z "$(find build/front -maxdepth 1 -type d -name 'run.*' -print -quit)"
cp /tmp/callbacks.cpp src/S10_sdk_deploy/main.cpp
bash src/S10_sdk_deploy/build-s10.sh "${S10_JOBS:-6}" > /tmp/evidence/callback-build.log 2>&1
(source install/setup.bash; python3 /tmp/callbacks.py) 2>&1 | tee /tmp/evidence/callbacks.log
