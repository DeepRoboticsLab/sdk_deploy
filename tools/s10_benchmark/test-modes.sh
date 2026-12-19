#!/bin/bash
# Compile each upstream command selection in an isolated disposable copy.
set -eo pipefail
test -f /.dockerenv
test "$(ls /sys/class/net)" = lo
[[ "$PWD" == /tmp/* && ! -e .git ]] || exit 2
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 CCACHE_DISABLE=1
ulimit -c 0
tools=$(dirname "$(realpath "$0")")
main=src/S10_sdk_deploy/main.cpp
grep -q '^    std::shared_ptr<.*RemoteCommandType::kKeyBoard' "$main"
original=$(mktemp)
cp "$main" "$original"
trap 'cp "$original" "$main"' EXIT
for name in DDS Gamepad KeyBoard; do
    sed "s/RemoteCommandType::kKeyBoard/RemoteCommandType::k$name/" "$original" > "$main"
    bash src/S10_sdk_deploy/build-s10.sh "${S10_JOBS:-6}" > "$name-build.log" 2>&1 || { tail -20 "$name-build.log"; exit 1; }
    echo "Checking $name"
    (source install/setup.bash; python3 "$tools/loopback.py" "$1" "$2" "--${name,,}") || { tail -12 loopback-node.log; exit 1; }
    cp loopback-node.log "$name-node.log"
done
