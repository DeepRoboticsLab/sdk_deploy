#!/bin/bash
# Compare all five action columns for the same inputs on both revisions.
set -eo pipefail
src=$(dirname "$(realpath "$0")")
test -f /.dockerenv
test "$(ls /sys/class/net)" = lo
export OPENBLAS_NUM_THREADS=1
tmp=$(mktemp -d)
sed '/MatXf output = action.ConvertToMat();/a\      std::cout.write(reinterpret_cast<const char*>(output.data()), output.size()*sizeof(float));' "$src/probe.cpp" | sed '/std::cout<<"PASS/d' > "$tmp/trace.cpp"
for name in original candidate; do
  (
    cd "/tmp/$name"
    p=src/S10_sdk_deploy
    o=$p/third_party/onnxruntime/x86
    params=()
    if [[ $name == candidate ]]; then params+=(build/front/CMakeFiles/front.dir/run_policy/s10_gains.cpp.o); fi
    g++ -std=gnu++17 -O3 -DNDEBUG -fPIC -I$p/include/types -I$p/include/utils -I$p/third_party/eigen -I$p/run_policy -I$o/include "$tmp/trace.cpp" "${params[@]}" -L$o/lib -Wl,-rpath,$PWD/$o/lib -lonnxruntime -o "$tmp/$name"
    "$tmp/$name" 81 2.25 > "$tmp/$name.bin"
    test "$(wc -c < "$tmp/$name.bin")" -eq 99200
    sha256sum "$tmp/$name.bin"
  )
done
cmp "$tmp/original.bin" "$tmp/candidate.bin"
echo 'PASS 24,800 values match byte for byte for the changed gains, including re-entry.'
