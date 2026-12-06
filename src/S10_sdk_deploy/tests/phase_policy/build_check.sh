#!/usr/bin/env bash
set -euo pipefail
test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sdk_root="$(cd -- "$test_dir/../.." && pwd)"
ort_root="${S10_ORT_ROOT:-$sdk_root/third_party/onnxruntime/x86}"
build_dir="${S10_PHASE_BUILD_DIR:-$test_dir/build}"
mkdir -p -- "$build_dir"
g++ -std=c++17 -O2 "$test_dir/offline_runner_check.cpp" \
 -I"$sdk_root/run_policy" -I"$sdk_root/include/types" -I"$sdk_root/include/utils" \
 -I/usr/include/eigen3 -I"$ort_root/include" -L"$ort_root/lib" \
 -Wl,-rpath,"$ort_root/lib" -lonnxruntime -pthread -o "$build_dir/offline_runner_check"
"$build_dir/offline_runner_check" "$sdk_root/policy/policy.onnx" \
 "${1:-$sdk_root/policy/low_speed_factory_v110.onnx}" "${2:-$build_dir/native_trace.csv}"
