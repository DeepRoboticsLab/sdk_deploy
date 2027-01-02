#!/usr/bin/env bash
# Runs only in an isolated container. Never use on a robot.
set -eo pipefail
stock=$(realpath "${1:?stock workspace}")
candidate=$(realpath "${2:?candidate workspace}")
out=$(realpath -m "${3:?new results directory}")
platform=${4:-arm}
jobs=${5:-4}
tools="$candidate/tools"
export PYTHONHASHSEED=42 PYTHONDONTWRITEBYTECODE=1 MAKEFLAGS="-j$jobs" CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
export CCACHE_DISABLE=1 CMAKE_GENERATOR="Unix Makefiles"
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$tools:$PYTHONPATH" python3 -c 'from s10_smoke import guard; guard()'
mkdir "$out"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir "$work/src"
cp -a "$candidate"/src/{S10_sdk_deploy,drdds} "$work/src/"
cd "$work"
build() {
    colcon build --packages-up-to s10_sdk_deploy --cmake-args "-DBUILD_PLATFORM=$platform" >"$out/$1.log" 2>&1
}
check_gains() {
    python3 "$tools/s10_check/elf_gains.py" --expect "$1" . >"$out/elf-$1.json"
}
run_smoke() (
    local label=$1
    shift
    source install/local_setup.bash
    python3 "$tools/s10_smoke.py" --workspace . "$@" >"$out/$label.json" 2>"$out/$label.log"
    cat "$out/$label.json"
)
echo 'Building with factory settings'
build default
check_gains default
run_smoke keyboard-default
echo 'Editing only the copied gains'
PYTHONPATH="$tools:$PYTHONPATH" python3 -c 'from s10_bench import edit_gains;print(edit_gains("."))' >"$out/gains.diff"
build edited
check_gains edited
run_smoke keyboard-edited --edited
echo 'Verifying both DDS input topics in a disposable build'
sed -i 's/RemoteCommandType::kKeyBoard/RemoteCommandType::kDDS/' src/S10_sdk_deploy/main.cpp
build dds
run_smoke dds-edited --input dds --edited
echo 'Comparing the two sets of ROS interfaces'
mkdir "$work/original"
cp -a "$stock/src" "$work/original/"
(cd original && build original)
python3 "$tools/s10_check/compare_drdds.py" "$work/original" . >"$out/interfaces.json"
echo 'Checking the bundled gamepad protocol without starting UDP'
sdk=src/S10_sdk_deploy
c++ -std=c++17 -O3 -DNDEBUG -DJSON_NO_IO -DJSON_HAS_FILESYSTEM=0 -DJSON_HAS_EXPERIMENTAL_FILESYSTEM=0 -pthread -I"$sdk/include/types" -I"$sdk/include/utils" \
    -I"$sdk/interface/user_command" -I"$sdk/interface/network" -I"$sdk/third_party/eigen" \
    "$tools/s10_check/gamepad.cpp" -o gamepad-check >"$out/gamepad-build.log" 2>&1
./gamepad-check >"$out/gamepad.log" 2>&1
echo 'Checking the four policy configurations'
python3 "$tools/s10_check/check.py" --baseline "$stock" --candidate "$candidate" --platform "$platform" \
    >"$out/policy.json" 2>"$out/policy-build.log"
echo 'Offline integration checks passed'
