#!/usr/bin/env bash
# Run from a checkout with the upstream reference below available locally.
set -eo pipefail
cd "$(dirname "$0")/.."
base=4aea16eae38dca32fe067cdd462cba0524fb8126
image=${S10_IMAGE:-ros:jazzy-ros-base@sha256:87607f86c5b50042f4f0c966554e0e0b8ebf31b95834b7fd37855a81995be363}
rounds=${ROUNDS:-3}
jobs=${JOBS:-4}
case "${1:-}" in
    "") git cat-file -e "$base^{commit}" ;;
    --repeat-only) ;;
    *) echo "Usage: bash tools/reproduce_s10.sh [--repeat-only]" >&2; exit 2 ;;
esac
out=$(mktemp -d "$PWD/../s10-results.XXXXXXXX")
echo "Results directory $out"
container=$(docker run -d --network none --ipc=private "$image" sleep infinity)
cleanup() {
    docker cp "$container:/results/." "$out/" || true
    docker rm -f "$container" >/dev/null || true
}
trap cleanup EXIT
docker exec "$container" mkdir /original /current /results
docker exec "$container" bash -c 'cat /etc/os-release; dpkg-query -W python3-colcon-cmake python3-colcon-core ros-jazzy-rclcpp ros-jazzy-rosidl-generator-py python3-lark python3-empy; date -u' >"$out/environment.txt"
printf 'upstream=%s\nimage=%s\n' "$base" "$image" >>"$out/environment.txt"
case "$(docker exec "$container" uname -m)" in
    aarch64) platform=arm ;;
    x86_64) platform=x86 ;;
    *) echo 'Unsupported architecture' >&2; exit 1 ;;
esac
if [[ "${1:-}" != --repeat-only ]]; then
    git archive "$base" src/S10_sdk_deploy src/drdds | docker exec -i "$container" tar -xf - -C /original
fi
export COPYFILE_DISABLE=1
tar_args=()
if [[ "$(uname)" == Darwin ]]; then tar_args+=(--no-xattrs); fi
tar "${tar_args[@]}" --exclude=.DS_Store --exclude=__pycache__ -cf - src/S10_sdk_deploy src/drdds tools \
    | docker exec -i "$container" tar -xf - -C /current
if [[ "${1:-}" == --repeat-only ]]; then
    if [[ "$platform" != arm ]]; then
        echo 'Consecutive testing requires ARM64 Linux' >&2
        exit 2
    fi
    docker exec "$container" /ros_entrypoint.sh python3 /current/tools/s10_repeat.py \
        /results/continuous --jobs "$jobs" --runs "${REPEAT_RUNS:-20}"
    exit 0
fi
docker exec "$container" /ros_entrypoint.sh python3 /current/tools/s10_bench.py \
    --baseline /original --candidate /current --platform "$platform" \
    --output /results/builds --jobs "$jobs" --rounds "$rounds" --rest-seconds "${REST_SECONDS:-0}"
# Run a separate consecutive series with no artificial pause between builds.
# Keep the four-worker series as the default. An explicit run count
# opts other worker counts into their own, separately recorded series.
if [[ "$platform" == arm && "${REPEAT_RUNS:-20}" != 0 && ( "$jobs" == 4 || -n "${REPEAT_RUNS:-}" ) ]]; then
    docker exec "$container" /ros_entrypoint.sh python3 /current/tools/s10_repeat.py \
        /results/continuous --jobs "$jobs" --runs "${REPEAT_RUNS:-20}"
fi
docker exec "$container" bash /current/tools/s10_check/integration.sh \
    /original /current /results/integration "$platform" "$jobs"
docker exec "$container" python3 /current/tools/s10_report.py /results
