#!/bin/bash
# Run from the workspace root with ROS 2 Humble sourced. Use a dedicated workspace.
set -eo pipefail
jobs=${1:-6}
[[ $jobs =~ ^[1-9][0-9]*$ && $jobs -ge 2 ]] || { echo 'Specify at least two jobs.' >&2; exit 2; }
[[ $ROS_DISTRO == humble && -d src/drdds && -f src/S10_sdk_deploy/main.cpp ]] ||
  { echo 'Source Humble and run from the S10 workspace root.' >&2; exit 2; }
case "$(uname -m)" in
  x86_64) platform=x86 ;;
  aarch64) platform=arm ;;
  *) echo 'Expected native x86_64 or aarch64.' >&2; exit 2 ;;
esac
export CCACHE_DISABLE=1
mkdir -p build/front
exec 9>build/front/run.lock
flock -n 9 || { echo 'Another S10 build is active.' >&2; exit 1; }
sdk=s10_sdk_deploy
ready=build/front/colcon.sha256
# Reuse only the dedicated, isolated workspace created by this entry point.
# CMake still checks all targets and dependencies. Colcon owns the environment
# hooks and must recreate them on the first build or after metadata changes.
metadata() {
  local pkg
  sha256sum "$0" src/{drdds,S10_sdk_deploy}/package.xml \
    install/.colcon_install_layout install/{,local_}setup.* install/_local_setup_util_*.py \
    build/{front,drdds,s10_sdk_deploy}/CMakeCache.txt || return 1
  for pkg in drdds "$sdk"; do
    sha256sum "install/$pkg/share/colcon-core/packages/$pkg" \
      "install/$pkg/share/$pkg"/package.* "install/$pkg/share/$pkg"/hook/* || return 1
  done
}
native=false
for dir in front drdds "$sdk"; do
  cache=build/$dir/CMakeCache.txt
  [[ -f $cache ]] || continue
  source_dir=S10_sdk_deploy
  option=S10_PIPELINE
  if [[ $dir == front ]]; then option=S10_FRONT; fi
  if [[ $dir == drdds ]]; then source_dir=drdds; fi
  if ! grep -Fxq "CMAKE_CACHEFILE_DIR:INTERNAL=$PWD/build/$dir" "$cache" ||
     ! grep -Fxq "CMAKE_HOME_DIRECTORY:INTERNAL=$PWD/src/$source_dir" "$cache" ||
     ! grep -Fxq 'CMAKE_GENERATOR:INTERNAL=Unix Makefiles' "$cache" ||
     ! grep -Eq "^BUILD_PLATFORM:[^=]+=$platform$" "$cache" ||
     ! grep -Eq "^${option}:[^=]+=ON$" "$cache" ||
     { [[ $dir != front ]] && ! grep -Fxq "CMAKE_INSTALL_PREFIX:PATH=$PWD/install/$dir" "$cache"; }; then
    echo "Incompatible $cache. Use a fresh, dedicated S10 workspace." >&2
    exit 2
  fi
done
if [[ -s $ready && -f build/front/Makefile && -f build/front/objects.cmake &&
      -f build/drdds/Makefile && -f build/$sdk/Makefile ]] &&
    sha256sum --status --strict -c "$ready"; then
  native=true
fi
rm -f "$ready"
export S10_PARENT=$$
S10_RUN_DIR=$(mktemp -d "$PWD/build/front/run.XXXXXXXX")
export S10_RUN_DIR
cleanup() {
  wait "$front_pid" || true
  rm -f "$S10_RUN_DIR/ok" "$S10_RUN_DIR/failed" "$S10_RUN_DIR/configured"
  rmdir "$S10_RUN_DIR"
}
front_jobs=$((jobs / 2))
(
  trap 'touch "$S10_RUN_DIR/failed"' ERR
  export CMAKE_BUILD_PARALLEL_LEVEL=$front_jobs MAKEFLAGS=-j$front_jobs
  if ! $native; then
    cmake -S src/S10_sdk_deploy -B build/front -G "Unix Makefiles" -DS10_FRONT=ON -DBUILD_PLATFORM="$platform"
    touch "$S10_RUN_DIR/configured"
  fi
  cmake --build build/front
  # A native build can regenerate objects.cmake before compiling.
  if $native; then touch "$S10_RUN_DIR/configured"; fi
  touch "$S10_RUN_DIR/ok"
  # The SDK packaging project only checks the front objects. Use this
  # group's freed job slots for that check while drdds finishes the link.
  if $native; then
    cmake --build "build/$sdk" | tee "build/$sdk/s10-build.log"
  fi
) &
front_pid=$!
export S10_FRONT_PID=$front_pid
trap cleanup EXIT
export CMAKE_BUILD_PARALLEL_LEVEL=$((jobs - front_jobs)) MAKEFLAGS=-j$((jobs - front_jobs))
if $native; then
  echo "Rebuilding configured S10 workspace"
  cmake --build build/drdds --target install | tee build/drdds/s10-build.log
  wait "$front_pid"
  # The linked controller and both build groups must succeed before install.
  cmake --install "build/$sdk" | tee -a "build/$sdk/s10-build.log"
else
  colcon build --paths src/drdds src/S10_sdk_deploy --packages-up-to "$sdk" --cmake-args -G "Unix Makefiles" -DBUILD_PLATFORM="$platform" -DS10_PIPELINE=ON
  wait "$front_pid"
fi
linked=build/drdds/s10/rl_deploy
installed=install/$sdk/lib/$sdk/rl_deploy
# A sub-second relink can fall inside CMake's install timestamp tolerance.
if [[ ! -x $installed ]] || ! cmp -s "$linked" "$installed"; then
  if $native; then
    CMAKE_INSTALL_ALWAYS=1 cmake --install "build/$sdk" | tee -a "build/$sdk/s10-build.log"
  else
    CMAKE_INSTALL_ALWAYS=1 cmake --install "build/$sdk"
  fi
  test -x "$installed"
  cmp "$linked" "$installed"
fi
metadata > "$ready.tmp"
mv "$ready.tmp" "$ready"
