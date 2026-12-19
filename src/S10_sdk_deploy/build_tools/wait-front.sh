#!/bin/bash
set -eu
: "${S10_RUN_DIR:?Run build-s10.sh to coordinate the two compiler groups}"
marker="$S10_RUN_DIR/${1:-ok}"
while [[ ! -e "$marker" ]]; do
  if [[ ! -d "$S10_RUN_DIR" || -e "$S10_RUN_DIR/failed" ]] || ! kill -0 "$S10_PARENT" 2>/dev/null; then
    echo 'The S10 controller build failed or was interrupted.' >&2
    exit 1
  fi
  # SIGKILL bypasses the worker's ERR trap. Recheck after probing the PID
  # because a successful worker can also exit during this iteration.
  if ! kill -0 "$S10_FRONT_PID" 2>/dev/null && [[ ! -e "$marker" ]]; then
    echo 'The S10 compiler group exited without completing.' >&2
    exit 1
  fi
  sleep 0.03
done
