#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
case "$(uname -m)" in
  aarch64) arch=arm ;;
  x86_64) arch=x86 ;;
  *) echo 'Use Linux aarch64 or x86_64' >&2; exit 1 ;;
esac
ort="$PWD/third_party/onnxruntime/$arch"
mkdir -p "${1:?pass an absolute output directory}"
for mode in stock assisted; do
  flags=()
  if [[ "$mode" == assisted ]]; then flags+=(-DS10_LOW_SPEED_ASSIST); fi
  c++ -std=c++17 -O2 -fPIC -shared -fvisibility-inlines-hidden -Wl,-Bsymbolic \
    -Iinclude/types -Iinclude/utils -Irun_policy -Ithird_party/eigen -I"$ort/include" \
    "${flags[@]}" scripts/low_speed/runner.cpp -L"$ort/lib" -Wl,-rpath,"$ort/lib" \
    -lonnxruntime -pthread -o "$1/$mode.so"
done
