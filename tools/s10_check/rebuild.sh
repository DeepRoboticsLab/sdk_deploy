#!/usr/bin/env bash
# Run separately from timing with the Jazzy underlay sourced. Only the
# disposable source copy is changed. No robot process is started.
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
case "$(uname -m)" in
  aarch64) platform=arm ;;
  x86_64) platform=x86 ;;
  *) echo "Unsupported architecture" >&2; exit 1 ;;
esac
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir "$work/src"
cp -a "$root"/src/{S10_sdk_deploy,drdds} "$work/src/"
cd "$work"
export MAKEFLAGS=-j4 CMAKE_BUILD_PARALLEL_LEVEL=4 CCACHE_DISABLE=1 CMAKE_GENERATOR='Unix Makefiles'

build() {
    if ! colcon build "$1" s10_sdk_deploy --cmake-args "-DBUILD_PLATFORM=$platform" >rebuild.log 2>&1; then
        tail -60 rebuild.log >&2
        exit 1
    fi
    grep -Eh 'Generating [^d]|Building CXX object .*s10_|Linking CXX executable|Built target rl_deploy$' \
        log/latest_build/*/streams.log || true
}
repair() {
    local file="$1"
    echo "Removing $file in the test copy"
    sha256sum "$file" >before.sha
    rm "$file"
    build --packages-up-to
    sha256sum -c before.sha
}

echo 'Clean build'
build --packages-up-to
echo 'No changes'
build --packages-up-to
if grep -q 'Building C' log/latest_build/*/streams.log; then
    echo 'Unexpected compilation' >&2
    exit 1
fi
generated=build/drdds
if [[ -d "$generated/ros/rosidl_adapter" ]]; then generated+=/ros; fi
repair "$generated"/rosidl_generator_cpp/drdds/msg/joints_data.hpp
repair "$generated"/rosidl_typesupport_fastrtps_cpp/drdds/msg/detail/dds_fastrtps/joints_data__type_support.cpp
repair "$generated"/rosidl_generator_py/drdds/msg/_steer.py
echo 'Touch main.cpp and rebuild only the SDK'
touch src/S10_sdk_deploy/main.cpp
build --packages-select
grep -q 'Building CXX object .*s10_controller' log/latest_build/s10_sdk_deploy/streams.log
echo 'Touch transport.cpp and check the SDK rebuild scope'
touch src/S10_sdk_deploy/components/transport.cpp
build --packages-select
streams=log/latest_build/s10_sdk_deploy/streams.log
grep -q 'Building CXX object .*s10_transport' "$streams"
test "$(grep -c 'Building CXX object' "$streams")" -eq 1
echo 'Change only the SDK manifest and check package version propagation'
sed -i 's#<version>1.4.1</version>#<version>1.4.321</version>#' src/S10_sdk_deploy/package.xml
build --packages-select
grep -Fq 'set(PACKAGE_VERSION "1.4.321")' \
    install/s10_sdk_deploy/share/s10_sdk_deploy/cmake/s10_sdk_deployConfig-version.cmake
if [[ -f build/drdds/s10-parser.cmake ]] &&
   grep -Eq 'Generating (ROSIDL|Python code|Rust code)|Building C(X{2})? object' log/latest_build/s10_sdk_deploy/streams.log; then
    echo 'Unexpected regeneration or compilation for SDK-only manifest edit' >&2
    exit 1
fi
echo 'Modify the drdds manifest and check both installed versions'
sed -i 's#<version>1.2.0</version>#<version>1.2.321</version>#' src/drdds/package.xml
build --packages-up-to
grep -Fq 'set(PACKAGE_VERSION "1.2.321")' install/drdds/share/drdds/cmake/drddsConfig-version.cmake
grep -Fq 'set(PACKAGE_VERSION "1.4.321")' \
    install/s10_sdk_deploy/share/s10_sdk_deploy/cmake/s10_sdk_deployConfig-version.cmake
if [[ -f build/drdds/s10-parser.cmake ]]; then
    repair build/drdds/drdds-package.cmake
    repair build/drdds/S10_sdk_deploy-package.cmake
fi
echo 'Add one field to a message in the disposable copy'
printf '\nstring test_build_field\n' >>src/drdds/msg/StdMsgInt32.msg
build --packages-up-to
grep -q 'test_build_field' install/drdds/include/drdds/drdds/msg/detail/std_msg_int32__struct.hpp
grep -q 'test_build_field' install/drdds/lib/python*/site-packages/drdds/msg/_std_msg_int32.py
echo 'PASS for no-op, C++/Fast DDS/Python recovery, standalone SDK, transport scope, SDK manifest isolation, both manifests and IDL edit'
