#!/usr/bin/env bash
set -euo pipefail

PLATFORM="${BUILD_PLATFORM:-x86}"
BUILD_DIR="${BUILD_DIR:-build_fast}"
GENERATOR="${GENERATOR:-Ninja}"

if ! command -v ccache >/dev/null 2>&1; then
  echo "ccache is required: sudo apt-get install -y ccache" >&2
  exit 1
fi
if [ "$GENERATOR" = "Ninja" ] && ! command -v ninja >/dev/null 2>&1; then
  echo "ninja is required: sudo apt-get install -y ninja-build" >&2
  exit 1
fi

# ROS setup scripts are not safe under `set -u`; restore strict mode afterward.
set +u
source /opt/ros/humble/setup.bash
set -u
rm -rf "$BUILD_DIR" install log
ccache -z >/dev/null
colcon build \
  --packages-up-to s10_sdk_deploy \
  --build-base "$BUILD_DIR" \
  --cmake-args \
    -G "$GENERATOR" \
    -DBUILD_PLATFORM="$PLATFORM" \
    -DS10_USE_FAST_LINKER=ON \
    -DS10_FAST_INTERFACE_SET=ON \
    -DS10_FAST_DEPLOY_MODE=ON \
    -DCMAKE_C_COMPILER_LAUNCHER=ccache \
    -DCMAKE_CXX_COMPILER_LAUNCHER=ccache
ccache -s
