#!/bin/sh
# Ultra-fast POSIX RULE_LAUNCH_CUSTOM front-end for parallel_rosidl.py.
# - Short-circuits already-generated ROSIDL steps in <1 ms via per-generator
#   .parallel_done sentinels (eliminating 8-9 redundant Python interpreter cold starts).
# - Invalidates sentinels automatically whenever rosidl_adapter re-runs.
# - Passes non-ROSIDL custom commands directly via exec with zero Python overhead.

PY="$1"
shift

ARGS_FILE=""
IS_ADAPTER=0
PREV=""
for tok in "$@"; do
  if [ "$PREV" = "--generator-arguments-file" ]; then
    ARGS_FILE="$tok"
  fi
  case "$tok" in
    *rosidl_adapter*) IS_ADAPTER=1 ;;
  esac
  PREV="$tok"
done

if [ "$IS_ADAPTER" -eq 1 ]; then
  rm -f ./*__arguments.json.parallel_done 2>/dev/null || true
  exec "$@"
fi

if [ -n "$ARGS_FILE" ]; then
  DONE_FILE="${ARGS_FILE}.parallel_done"
  if [ -f "$DONE_FILE" ] && [ ! "$ARGS_FILE" -nt "$DONE_FILE" ]; then
    exit 0
  fi
  SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
  exec "$PY" -O "${SCRIPT_DIR}/parallel_rosidl.py" "$@"
fi

exec "$@"
