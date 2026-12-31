set -eo pipefail
source /opt/ros/humble/setup.bash
cd ~/"$1"
source install/setup.bash
export ROS_DOMAIN_ID=114 ROS_LOCALHOST_ONLY=1
runner="install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy"
ldd "$runner" > deps.txt
if grep -q 'not found' deps.txt; then exit 1;fi
python3 ~/smoke.py "$runner" >smoke.log 2>&1
tail -1 smoke.log
obj=$(find build/s10_sdk_deploy -name s10_gains.cpp.o -print -quit)
test -n "$obj"
nm -C "$runner" | grep s10PolicyGains
obj="$PWD/$obj"
cd src/S10_sdk_deploy
ort=$PWD/third_party/onnxruntime/arm
c++ -std=c++17 -O2 -Iinclude/types -Iinclude/utils -Irun_policy -Ithird_party/eigen -Iinterface/user_command -Iinterface/network -I/usr/include/jsoncpp -I"$ort/include" ~/regression.cpp "$obj" -L"$ort/lib" -Wl,-rpath,"$ort/lib" -lonnxruntime -ljsoncpp -pthread -o ../../regression >../../regression-build.log 2>&1
../../regression >../../regression.log 2>&1
tail -4 ../../regression.log
