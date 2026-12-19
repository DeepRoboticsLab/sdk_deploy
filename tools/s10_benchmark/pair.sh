#!/bin/bash
# Compare stock and patched S10 sources in a disposable network-disabled Linux container.
set -eo pipefail
source /opt/ros/humble/setup.bash
test "$(ls /sys/class/net)" = lo
export HOME=/tmp/ros-user ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
jobs=${S10_JOBS:-6}
export CCACHE_DISABLE=1 MAKEFLAGS=-j$jobs CMAKE_BUILD_PARALLEL_LEVEL=$jobs
mkdir -p "$HOME"
cd /tmp
mkdir evidence
sha256sum /tmp/s10-build.patch
uname -smr
gcc -dumpfullversion
cmake --version
echo "ROS $ROS_DISTRO, $MAKEFLAGS, CCACHE_DISABLE=$CCACHE_DISABLE"
cat /sys/fs/cgroup/cpu.max /sys/fs/cgroup/memory.max
order=(candidate original)
if [[ ${ORIGINAL_FIRST:-0} == 1 ]]; then order=(original candidate); fi
for n in "${order[@]}"; do
  mkdir "$n"
  tar xf /tmp/upstream.tar -C "$n"
done
(cd candidate && git apply /tmp/s10-build.patch)
echo "Build order: ${order[*]}"
for n in "${order[@]}"; do
  (
    cd "$n"
    test ! -e build && test ! -e install || exit 1
    run=/tmp/evidence/$n
    mkdir "$run"
    exe=install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy
    build() {
      local -a cmd=(colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=x86)
      if [[ $n == candidate ]]; then cmd=(bash src/S10_sdk_deploy/build-s10.sh "$jobs"); fi
      printf '%s ' "${cmd[@]}" > "$run/$1.cmd"
      touch /tmp/buildstart
      local stamp t ms
      stamp=$(python3 /tmp/measure.py "$run/$1" "${cmd[@]}") || { tail -40 "$run/$1.log"; exit 1; }
      read -r t ms <<< "$stamp"
      echo "$n $1 $ms ms"
      if [[ $1 == clean ]]; then
        echo "$t start (ns)" > "$run/timeline.txt"
        find build -type f \( -name '*.o' -o -name '*.so' -o -name rl_deploy -o -name batch.stamp -o -name '*.a' \) -printf '%T@ %p\n' | sort -n >> "$run/timeline.txt"
        cp log/latest_build/drdds/streams.log "$run/streams.log"
      fi
      find build -name '*.o' -newer /tmp/buildstart | sort > "$run/$1.objects"
      wc -l "$run/$1.objects"
      if [[ $n == candidate && $1 == gains ]]; then
        grep -Fxq 'Rebuilding configured S10 workspace' "$run/$1.log"
        cp build/s10_sdk_deploy/s10-build.log "$run/$1-sdk.log"
        cp build/drdds/s10-build.log "$run/$1-drdds.log"
      else
        cp log/latest_build/s10_sdk_deploy/stdout.log "$run/$1-sdk.log"
        cp log/latest_build/drdds/stdout.log "$run/$1-drdds.log"
      fi
      sha256sum "$exe" | tee "$run/$1.sha256"
    }
    sleep 5
    build clean
    find build/drdds/rosidl_* -type f \( -name '*.c' -o -name '*.cpp' -o -name '*.h' -o -name '*.hpp' -o -name '*.rs' -o -name '*.py' \) -exec sha256sum {} + | sort > "$run/generated.txt"
    if [[ $n == candidate ]]; then
      gains=src/S10_sdk_deploy/run_policy/s10_gains.cpp
      sed -i 's/80\.f, 80\.f, 80\.f/81.f, 80.f, 80.f/;s/2\.f, 2\.f, 2\.f/2.25f, 2.f, 2.f/' "$gains"
      grep -F '{81.f, 80.f, 80.f, 0.f}' "$gains"
      grep -F '{2.25f, 2.f, 2.f, 0.8f}' "$gains"
    else
      gains=src/S10_sdk_deploy/run_policy/s10_policy_runner.hpp
      sed -i 's/Vec4f(80, 80, 80, 0\.)/Vec4f(81, 80, 80, 0.)/;s/Vec4f(2, 2, 2, 0\.8)/Vec4f(2.25, 2, 2, 0.8)/' "$gains"
      grep -F 'kp_ = Vec4f(81, 80, 80, 0.)' "$gains"
      grep -F 'kd_ = Vec4f(2.25, 2, 2, 0.8)' "$gains"
    fi
    build gains
    if cmp -s "$run/clean.sha256" "$run/gains.sha256"; then
      echo "Installed executable did not change" >&2
      exit 1
    fi
    test "$(wc -l < "$run/gains.objects")" -eq 1
    if [[ $n == candidate ]]; then
      grep -q '/s10_gains\.cpp\.o$' "$run/gains.objects"
    else
      grep -q '/main\.cpp\.o$' "$run/gains.objects"
    fi
    cat "$run/gains.objects"
    source install/setup.bash
    python3 /tmp/interfaces.py write "$run/payloads" > "$run/serialization.log"
    find install -type f ! -name '*.pyc' | sort > "$run/installed.txt"
    for f in install/drdds/lib/*.so; do nm -D --defined-only "$f" |awk -v lib="$f" '{print lib,$3}'; done | sort -u > "$run/symbols.txt"
    ldd "$exe" > "$run/ldd.txt"
    if grep -q 'not found' "$run/ldd.txt"; then cat "$run/ldd.txt"; exit 1; fi
    awk '{print $1}' "$run/ldd.txt" | sort > "$run/links.txt"
    find install/drdds/include -type f -exec sha256sum {} + | sort > "$run/headers.txt"
  )
done
for n in original candidate; do
  other=original
  if [[ $n == original ]]; then other=candidate; fi
  (
    cd "$n"
    source install/setup.bash
    python3 /tmp/interfaces.py read "/tmp/evidence/$other/payloads" > "/tmp/evidence/$n/cross-read.log"
    echo "$n decoded 22 samples from $other"
  )
done
cd evidence
for f in serialization.log installed.txt symbols.txt links.txt headers.txt generated.txt; do
  diff -u "original/$f" "candidate/$f"
  echo "MATCH $f $(wc -l < original/$f)"
done
