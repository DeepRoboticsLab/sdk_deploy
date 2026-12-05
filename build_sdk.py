#!/usr/bin/env python3
"""Build/install the complete drdds + S10 SDK in one dependency graph.

Run from an activated ROS environment. No object/cache reuse is performed by
this script; remove build and install for a cold build. Standard colcon builds
of the two original packages remain supported.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import sysconfig
import time

parser = argparse.ArgumentParser()
parser.add_argument('--jobs', type=int, default=8)
parser.add_argument('--platform', choices=('arm', 'x86'), default='x86')
parser.add_argument('--generator', choices=('Unix Makefiles','Ninja'), default='Unix Makefiles')
parser.add_argument('--build-type', choices=('default','Release'), default='default')
args = parser.parse_args()
root = Path(__file__).resolve().parent
build = root / 'build/combined'
prefix = root / 'install/combined'
env = os.environ.copy()
env['CMAKE_BUILD_PARALLEL_LEVEL'] = str(args.jobs)
env['CCACHE_DISABLE'] = '1'
# colcon applies pkg-config hooks from its underlay. Do the equivalent for the
# direct CMake entry point (also needed by relocatable RoboStack installations).
pkg_paths = [str(Path(p) / 'lib/pkgconfig')
             for p in env.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if p]
if env.get('PKG_CONFIG_PATH'): pkg_paths.append(env['PKG_CONFIG_PATH'])
env['PKG_CONFIG_PATH'] = os.pathsep.join(pkg_paths)

def run(command):
    started = time.monotonic()
    subprocess.run(command, cwd=root, env=env, check=True)
    print("BUILD_PHASE", command[1], f"{time.monotonic() - started:.6f}", flush=True)

profile_args = []
if env.get('S10_CMAKE_PROFILE'):
    profile_args = ['--profiling-format=google-trace', '--profiling-output=' + env['S10_CMAKE_PROFILE']]
configure_command = ['cmake', '-S', str(root), '-B', str(build), '-G', args.generator,
     f'-DCMAKE_INSTALL_PREFIX={prefix}',
     '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON', '-DBUILD_TESTING=OFF',
     f'-DBUILD_PLATFORM={args.platform}',
     f'-DPython_EXECUTABLE={sys.executable}', f'-DPython3_EXECUTABLE={sys.executable}'] + profile_args
if args.build_type != 'default': configure_command.append('-DCMAKE_BUILD_TYPE='+args.build_type)
# The selected build system tracks CMake input dependencies itself. Re-run configuration explicitly
# only for a new build or changed invocation/toolchain; never cache compiled code.
configuration = {'command': configure_command, 'environment': {key: env.get(key) for key in (
    'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PKG_CONFIG_PATH', 'CC', 'CXX',
    'CFLAGS', 'CXXFLAGS', 'LDFLAGS')}}
manifest = build / 's10-configure.json'
if not (build / 'CMakeCache.txt').exists() or not manifest.exists() or json.loads(manifest.read_text()) != configuration:
    run(configure_command)
    manifest.write_text(json.dumps(configuration, indent=2))
run(['cmake', '--build', str(build), '--parallel', str(args.jobs)])
run(['cmake', '--install', str(build)])
# CMake's install timestamp check has one-second resolution. Fast incremental
# relinks can otherwise leave an older, same-size executable in the prefix.
run(['cmake', '-E', 'copy_if_different', str(build / 's10_sdk_deploy/rl_deploy'),
     str(prefix / 'lib/s10_sdk_deploy/rl_deploy')])

# Same merged-prefix layout as a ROS workspace. Keep the overlay relocatable;
# its ROS underlay must already be active, as it must be for compilation.
python_path = sysconfig.get_path('purelib', vars={'base': str(prefix), 'platbase': str(prefix)})
python_relative = os.path.relpath(python_path, prefix)
setup = '''# Source this file after the ROS underlay.
_s10_prefix="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")/combined" && pwd)"
export AMENT_PREFIX_PATH="$_s10_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export CMAKE_PREFIX_PATH="$_s10_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$_s10_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$_s10_prefix/PYTHON_RELATIVE${PYTHONPATH:+:$PYTHONPATH}"
unset _s10_prefix
'''.replace('PYTHON_RELATIVE', python_relative)
(root / 'install/setup.bash').write_text(setup)
print('Complete SDK installed:', prefix, flush=True)
