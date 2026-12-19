set -eo pipefail
test -f /.dockerenv
test "$(ls /sys/class/net)" = lo
source /opt/ros/humble/setup.bash
mkdir /tmp/invalid
cd /tmp/invalid
tar xf /tmp/upstream.tar
git apply /tmp/s10-build.patch
export HOME=/tmp/ros-user
script=src/S10_sdk_deploy/build-s10.sh
(
sha256sum /tmp/s10-build.patch
bash "$script" 3 > /tmp/invalid-pre.log 2>&1
exe=install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy
sha256sum "$exe"
touch /tmp/nostart
bash "$script" 3 > /tmp/invalid-no.log 2>&1
test -z "$(find build -name '*.o' -newer /tmp/nostart -print -quit)"
echo 'PASS no objects on unchanged rebuild'
python3 - <<'PY'
import json
from pathlib import Path
args = json.loads(Path('build/drdds/rosidl_generator_cpp__arguments.json').read_text())
dependencies = {Path(entry).resolve() for entry in args['target_dependencies']}
for item in ('/opt/ros/humble/lib/rosidl_generator_cpp/rosidl_generator_cpp',
             'src/drdds/template_cache.py', 'build/drdds/cpp_launch.py'):
    if Path(item).resolve(strict=True) not in dependencies:
        raise RuntimeError(f'Missing C++ generator dependency: {item}')
print('PASS C++ launcher, helper and original generator dependencies')
PY
touch src/drdds/template_cache.py
bash "$script" 3 > /tmp/invalid-tool.log 2>&1
grep -F 'Generating C++ code for ROS interfaces' log/latest_build/drdds/stdout.log
bash "$script" 3 > /tmp/invalid-after.log 2>&1
if grep -Fq 'Generating C++ code for ROS interfaces' log/latest_build/drdds/stdout.log; then
  echo 'Generator reran after inputs settled' >&2
  exit 1
fi
echo 'PASS template helper change regenerates C++ once'
touch /tmp/msgstart
echo 'float32 s10_probe_field' >> src/drdds/msg/JointData.msg
bash "$script" 3 > /tmp/invalid-msg.log 2>&1
find build -name '*.o' -newer /tmp/msgstart | sort
source install/setup.bash
python3 -c "from drdds.msg import JointData; assert JointData(s10_probe_field=3.5).s10_probe_field == 3.5"
grep -q s10_probe_field install/drdds/include/drdds/drdds/msg/detail/joint_data__struct.hpp
test "$exe" -nt /tmp/msgstart
sha256sum "$exe"
echo 'PASS new installed field, C++ and Python, executable reinstalled'
) 2>&1 | tee /tmp/evidence/cache-check.log
