#!/bin/bash
# Exercise the synchronization guard without starting the controller.
set -eo pipefail
test -f /.dockerenv
test "$(ls /sys/class/net)" = lo
guard=src/S10_sdk_deploy/build_tools/wait-front.sh
test -f "$guard"
export S10_PARENT=$$
S10_RUN_DIR=$(mktemp -d)
export S10_RUN_DIR
trap 'rm -f "$S10_RUN_DIR/ok" "$S10_RUN_DIR/failed" "$S10_RUN_DIR/configured"; rmdir "$S10_RUN_DIR"' EXIT
sleep 5 &
export S10_FRONT_PID=$!
kill -KILL "$S10_FRONT_PID"
wait "$S10_FRONT_PID" 2>/dev/null || true
expect_failure() {
    local code=0
    timeout 2 bash "$guard" "$@" || code=$?
    test "$code" = 1
}
expect_failure configured
expect_failure
touch "$S10_RUN_DIR/configured"
timeout 2 bash "$guard" configured
touch "$S10_RUN_DIR/ok"
timeout 2 bash "$guard"
echo 'PASS dead worker before configuration or completion returns 1, completion markers return 0'
