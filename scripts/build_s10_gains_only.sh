#!/usr/bin/env bash
set -euo pipefail

# Rebuild only the S10 target after editing run_policy/s10_policy_gains.cpp.
# This avoids colcon's workspace-level dispatch overhead.

SOURCE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$SOURCE_DIR/build_fast/s10_sdk_deploy}"
GENERATOR="${GENERATOR:-Ninja}"

if [ "$GENERATOR" = "Ninja" ] && [ ! -f "$BUILD_DIR/build.ninja" ]; then
  echo "No Ninja build directory found at: $BUILD_DIR" >&2
  echo "Run scripts/build_s10_fast.sh once first." >&2
  exit 1
fi

if [ "$GENERATOR" = "Ninja" ]; then
  ninja -C "$BUILD_DIR" rl_deploy
else
  cmake --build "$BUILD_DIR" --target rl_deploy
fi
