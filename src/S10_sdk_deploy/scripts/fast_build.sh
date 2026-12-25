#!/usr/bin/env bash
# Fast build & reproducible benchmark helper for S10 SDK Deploy (Bounty 2)
# 100% compliant: full drdds IDL/Python/RMW, full third_party/gamepad, nlohmann/json.hpp, default Release optimization.
# Usage:
#   ./src/S10_sdk_deploy/scripts/fast_build.sh [--platform arm|x86] [--no-pch] [--no-unity] [--clean] [--benchmark] [-j N]
set -euo pipefail

PLATFORM="x86"
USE_PCH="ON"
USE_UNITY="ON"
CLEAN_BUILD=0
RUN_BENCHMARK=0
JOBS="$(nproc 2>/dev/null || echo 4)"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --platform) PLATFORM="$2"; shift 2 ;;
    --pch)      USE_PCH="ON"; shift ;;
    --no-pch)   USE_PCH="OFF"; shift ;;
    --unity)    USE_UNITY="ON"; shift ;;
    --no-unity) USE_UNITY="OFF"; shift ;;
    --clean)    CLEAN_BUILD=1; shift ;;
    --benchmark) RUN_BENCHMARK=1; shift ;;
    -j|--jobs)  JOBS="$2"; shift 2 ;;
    *) echo "Unknown argument: $1" >&2; exit 1 ;;
  esac
done

GENERATOR_ARGS=()
if command -v ninja >/dev/null 2>&1; then
  GENERATOR_ARGS+=(-G Ninja)
  echo "[fast_build] Using Ninja generator"
else
  echo "[fast_build] Ninja not found; falling back to default Make generator"
fi

export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS}"

CMAKE_ARGS=(
  "${GENERATOR_ARGS[@]}"
  "--no-warn-unused-cli"
  "-DBUILD_PLATFORM=${PLATFORM}"
  "-DS10_ENABLE_PCH=${USE_PCH}"
  "-DS10_ENABLE_UNITY_BUILD=${USE_UNITY}"
)

run_colcon_build() {
  local extra_args=("$@")
  colcon build \
    --packages-up-to s10_sdk_deploy \
    --parallel-workers "${JOBS}" \
    --cmake-args "${CMAKE_ARGS[@]}" "${extra_args[@]}"
}

if [[ "${CLEAN_BUILD}" -eq 1 || "${RUN_BENCHMARK}" -eq 1 ]]; then
  echo "[fast_build] Cleaning build/ install/ log/ ..."
  rm -rf build install log
fi

if [[ "${RUN_BENCHMARK}" -eq 1 ]]; then
  echo "=== [Benchmark 1/2] Clean Full Build (platform=${PLATFORM}, pch=${USE_PCH}, unity=${USE_UNITY}) ==="
  T0=$(date +%s.%N)
  run_colcon_build
  T1=$(date +%s.%N)
  FULL_TIME=$(awk "BEGIN {printf \"%.3f\", ${T1} - ${T0}}")
  echo "[RESULT] Clean Full Build Time: ${FULL_TIME} s"

  GAINS_FILE="src/S10_sdk_deploy/run_policy/s10_policy_gains.cpp"
  echo "=== [Benchmark 2/2] Incremental Build after tweaking kp in ${GAINS_FILE} ==="
  cp "${GAINS_FILE}" "${GAINS_FILE}.bak"
  trap 'mv -f "${GAINS_FILE}.bak" "${GAINS_FILE}" 2>/dev/null || true' EXIT

  sed -i 's/{80.0f, 80.0f, 80.0f, 0.0f}/{85.0f, 85.0f, 85.0f, 0.0f}/' "${GAINS_FILE}"

  T2=$(date +%s.%N)
  colcon build \
    --packages-select s10_sdk_deploy \
    --parallel-workers "${JOBS}" \
    --cmake-args "${CMAKE_ARGS[@]}"
  T3=$(date +%s.%N)
  INC_TIME=$(awk "BEGIN {printf \"%.3f\", ${T3} - ${T2}}")
  echo "[RESULT] Incremental kp/kd Build Time: ${INC_TIME} s"

  mv -f "${GAINS_FILE}.bak" "${GAINS_FILE}"
  trap - EXIT
else
  run_colcon_build
fi
