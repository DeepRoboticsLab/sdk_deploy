#!/bin/bash
set -eo pipefail
source /opt/ros/humble/setup.bash
cd "$1"
export MAKEFLAGS=-j"$2" CMAKE_BUILD_PARALLEL_LEVEL="$2" CCACHE_DISABLE=1 PYTHONHASHSEED=123
measure(){
  python3 - "$1" <<'PY'
import subprocess, time,sys,os
cmd=['colcon','build','--parallel-workers','2','--packages-up-to','s10_sdk_deploy','--cmake-args','-DBUILD_PLATFORM=arm']
start=time.monotonic()
with open(sys.argv[1]+'.log','w') as f:
 r=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT)
print(os.path.basename(os.getcwd()),sys.argv[1],time.monotonic()-start, r.returncode,flush=True)
sys.exit(r.returncode)
PY
  cp -rL log/latest_build "$1-details"
}
test ! -e build && test ! -e install || exit 2
measure clean
sleep 1.1
cd src/S10_sdk_deploy/run_policy
if test -f s10_gains.cpp; then
 sed -i 's/80.f, 80.f, 80.f/81.f, 81.f, 81.f/;s/2.f, 2.f, 2.f/2.1f, 2.1f, 2.1f/' s10_gains.cpp
else
 sed -i 's/Vec4f(80, 80, 80, 0.)/Vec4f(81, 81, 81, 0.)/;s/Vec4f(2, 2, 2, 0.8)/Vec4f(2.1, 2.1, 2.1, 0.8)/' s10_policy_runner.hpp
fi
cd ../../..
measure gains
grep -hE "Building |Linking " gains-details/*/stdout.log
