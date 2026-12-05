#!/bin/bash
# Run from a copied reproduction directory, with the robot's existing ROS sourced.
set -euo pipefail
: "${S10_RETEST_JOBS:=8}"
: "${S10_RETEST_OUTPUT:=rk3588_results}"
if [ "$(uname -m)" != aarch64 ]; then
  echo 'This script requires the target robot/native aarch64 host.' >&2
  exit 1
fi
for tool in python3 colcon cmake make aarch64-linux-gnu-g++; do
  command -v "$tool" >/dev/null
 done
mkdir -p "$S10_RETEST_OUTPUT"
python3 - "$S10_RETEST_OUTPUT/environment.json" <<'PY'
import json,os,platform,subprocess,sys
from pathlib import Path
def run(args):return subprocess.check_output(args,text=True,stderr=subprocess.STDOUT).strip()
def read(p):
 try:return p.read_text().strip()
 except OSError:return None
info={'platform':platform.platform(),'cpu':run(['lscpu']),'memory':read(Path('/proc/meminfo')),'jobs':int(os.environ.get('S10_RETEST_JOBS','8')),
 'versions':{c:run([c,'--version']) for c in ['cmake','make','aarch64-linux-gnu-g++','python3']},
 'governors':{str(p):read(p) for p in Path('/sys/devices/system/cpu').glob('cpu*/cpufreq/scaling_governor')},
 'temperature':{str(p):read(p) for p in Path('/sys/class/thermal').glob('thermal_zone*/temp')}}
Path(sys.argv[1]).write_text(json.dumps(info,indent=2))
PY
python3 benchmark_matrix.py --baseline sdk_deploy --optimized sdk_candidate \
  --output "$S10_RETEST_OUTPUT" --platform arm --jobs "$S10_RETEST_JOBS" --repeats 3
python3 sdk_candidate/build_sdk.py --platform arm --jobs "$S10_RETEST_JOBS"
echo 'Default gains rebuilt. Complete on-robot policy, input-mode and latency checks before acceptance.'
