#!/bin/bash
# Run from the workspace root with ROS 2 Humble sourced. Use a dedicated workspace.
set -eo pipefail
jobs=${1:-6}
[[ $jobs =~ ^[1-9][0-9]*$ && $jobs -ge 2 ]] || { echo 'Specify at least two jobs.' >&2; exit 2; }
[[ $ROS_DISTRO == humble && -d src/drdds && -f src/S10_sdk_deploy/main.cpp ]] ||
  { echo 'Source Humble and run from the S10 workspace root.' >&2; exit 2; }
case "$(uname -m)" in
  x86_64) platform=x86 ;;
  aarch64) platform=arm ;;
  *) echo 'Expected native x86_64 or aarch64.' >&2; exit 2 ;;
esac
export CCACHE_DISABLE=1
mkdir -p build/front
exec 9>build/front/run.lock
flock -n 9 || { echo 'Another S10 build is active.' >&2; exit 1; }
export S10_PARENT=$$
S10_RUN_DIR=$(mktemp -d "$PWD/build/front/run.XXXXXXXX")
export S10_RUN_DIR
cleanup() {
  wait "$front_pid" || true
  rm -f "$S10_RUN_DIR/ok" "$S10_RUN_DIR/failed" "$S10_RUN_DIR/configured"
  rmdir "$S10_RUN_DIR"
}
front_jobs=$((jobs / 2))
(
  trap 'touch "$S10_RUN_DIR/failed"' ERR
  export CMAKE_BUILD_PARALLEL_LEVEL=$front_jobs MAKEFLAGS=-j$front_jobs
  cmake -S src/S10_sdk_deploy -B build/front -G "Unix Makefiles" -DS10_FRONT=ON -DBUILD_PLATFORM="$platform"
  touch "$S10_RUN_DIR/configured"
  cmake --build build/front
  touch "$S10_RUN_DIR/ok"
) &
front_pid=$!
export S10_FRONT_PID=$front_pid
trap cleanup EXIT
export CMAKE_BUILD_PARALLEL_LEVEL=$((jobs - front_jobs)) MAKEFLAGS=-j$((jobs - front_jobs))
colcon build --packages-up-to s10_sdk_deploy --cmake-args -G "Unix Makefiles" -DBUILD_PLATFORM="$platform" -DS10_PIPELINE=ON
wait "$front_pid"
