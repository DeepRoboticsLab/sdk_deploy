#!/usr/bin/env bash
set -euo pipefail
test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sdk_root="$(cd -- "$test_dir/../.." && pwd)"
ort_root="${S10_ORT_ROOT:-$sdk_root/third_party/onnxruntime/x86}"
build_dir="${S10_PHASE_BUILD_DIR:-$test_dir/build}"
mkdir -p -- "$build_dir"
g++ -std=c++17 -O2 "$test_dir/v179_startup_replay.cpp" -I"$sdk_root/run_policy" -I"$sdk_root/include/types" -I"$sdk_root/include/utils" -I/usr/include/eigen3 -I"$ort_root/include" -L"$ort_root/lib" -Wl,-rpath,"$ort_root/lib" -lonnxruntime -pthread -o "$build_dir/v179_replay"
"$build_dir/v179_replay" "${1:-$sdk_root/policy/low_speed_factory_v179.onnx}" "$build_dir/v179_trace.csv" startup
if [ "$#" -ge 2 ]; then python3 "$test_dir/verify_v179_trace.py" "$build_dir/v179_trace.csv" "$2"; fi
