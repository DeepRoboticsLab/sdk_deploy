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
grep -Fxq 'Rebuilding configured S10 workspace' /tmp/invalid-no.log
linked=build/drdds/s10/rl_deploy
gains=src/S10_sdk_deploy/run_policy/s10_gains.cpp
cp "$exe" /tmp/initial-controller
previous=$(sha256sum "$exe")
for kp in 81 82 80; do
  sed -i -E "s/\{8[012]\.f, 80\.f/{$kp.f, 80.f/" "$gains"
  bash "$script" 8 > "/tmp/rapid-$kp.log" 2>&1
  cmp "$linked" "$exe"
  current=$(sha256sum "$exe")
  test "$current" != "$previous"
  previous=$current
done
cmp /tmp/initial-controller "$exe"
printf 'stale' > "$exe"
touch -r "$linked" "$exe"
bash "$script" 8 > /tmp/invalid-install.log 2>&1
cmp "$linked" "$exe"
test -x "$exe"
echo 'PASS rapid 80-81-82-80 edits, restored hash and same-timestamp install repair'
mv install/setup.bash /tmp/original-setup.bash
bash "$script" 3 > /tmp/invalid-setup.log 2>&1
cmp /tmp/original-setup.bash install/setup.bash
grep -Fq 'Starting >>> drdds' /tmp/invalid-setup.log
echo 'PASS colcon recovered missing workspace setup'
cp build/front/CMakeCache.txt /tmp/healthy-cache
sed -i 's|^CMAKE_CACHEFILE_DIR:INTERNAL=.*|CMAKE_CACHEFILE_DIR:INTERNAL=/tmp/old-location|' build/front/CMakeCache.txt
status=0
bash "$script" 3 > /tmp/invalid-path.log 2>&1 || status=$?
test "$status" = 2
grep -Fq 'Incompatible build/front/CMakeCache.txt' /tmp/invalid-path.log
cp /tmp/healthy-cache build/front/CMakeCache.txt
echo 'PASS moved cache rejected'
touch src/drdds/cmake/rosidl/FindPython3.cmake
bash "$script" 8 > /tmp/invalid-find.log 2>&1
grep -Fq 'Configuring done' /tmp/invalid-find.log
bash "$script" 8 > /tmp/invalid-repeat.log 2>&1
if grep -Fq 'Configuring done' /tmp/invalid-repeat.log; then exit 1; fi
echo 'PASS updating the lookup helper reconfigures once'
# The packaging check runs alongside the final link. Its failure must prevent
# installing that link and must invalidate the ready marker.
project=src/S10_sdk_deploy/CMakeLists.txt
cp "$project" /tmp/original-project.cmake
sed -i '/project(s10_sdk_deploy NONE)/a\  add_custom_target(packaging_failure ALL COMMAND ${CMAKE_COMMAND} -E false)' "$project"
sed -i 's/80\.f, 80\.f/81.f, 80.f/' "$gains"
status=0
timeout 40 bash "$script" 8 > /tmp/invalid-package.log 2>&1 || status=$?
test "$status" -gt 0 && test "$status" -lt 124 || exit 1
grep -Fq 'packaging_failure' /tmp/invalid-package.log
test ! -e build/front/colcon.sha256
cmp /tmp/initial-controller "$exe"
cp /tmp/original-project.cmake "$project"
bash "$script" 8 > /tmp/recovered-package.log 2>&1
if cmp -s /tmp/initial-controller "$exe"; then exit 1; fi
cmp "$linked" "$exe"
echo 'PASS failed package check preserved old install, successful retry installed new link'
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
grep -F 'Generating C++ code for ROS interfaces' /tmp/invalid-tool.log
bash "$script" 3 > /tmp/invalid-after.log 2>&1
if grep -Fq 'Generating C++ code for ROS interfaces' /tmp/invalid-after.log; then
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
