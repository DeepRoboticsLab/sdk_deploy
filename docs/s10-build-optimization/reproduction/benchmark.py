#!/usr/bin/env python3
"""Measure the complete drdds + S10 colcon build; run from an activated ROS shell."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import resource
import shutil
import subprocess
import sys
import time

p = argparse.ArgumentParser()
p.add_argument('--workspace', required=True, type=Path)
p.add_argument('--output', required=True, type=Path)
p.add_argument('--label', required=True)
p.add_argument('--jobs', type=int, default=8)
p.add_argument('--clean', action='store_true')
p.add_argument('--platform', default='x86')
p.add_argument('--builder', choices=('colcon','combined'), default='colcon')
p.add_argument('--generator', choices=('Ninja','Unix Makefiles'), default='Unix Makefiles')
p.add_argument('--build-type', choices=('Release','default'), default='default')
p.add_argument('--cmake-arg', action='append',default=[])
a = p.parse_args()
ws, out = a.workspace.resolve(), a.output.resolve()
out.mkdir(parents=True, exist_ok=True)
if a.clean:
    for name in ('build', 'install', 'log'):
        path = ws / name
        if path.exists():
            shutil.rmtree(path)
env = os.environ.copy()
env.update(CMAKE_BUILD_PARALLEL_LEVEL=str(a.jobs), MAKEFLAGS=f'-j{a.jobs}',
           CCACHE_DISABLE='1')
cmd = ['colcon', 'build', '--base-paths', 'src/drdds', 'src/S10_sdk_deploy',
       '--packages-up-to', 's10_sdk_deploy', '--executor', 'sequential',
       '--event-handlers', 'console_direct+', '--cmake-args', '-G', a.generator,
       f'-DBUILD_PLATFORM={a.platform}',
       '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON', '-DBUILD_TESTING=OFF',
       f'-DPython_EXECUTABLE={sys.executable}', f'-DPython3_EXECUTABLE={sys.executable}']
cmd.extend(a.cmake_arg)
if a.build_type != 'default': cmd.append('-DCMAKE_BUILD_TYPE='+a.build_type)
if a.builder == 'combined':
    cmd = [sys.executable, str(ws/'build_sdk.py'), '--jobs', str(a.jobs), '--platform', a.platform, '--generator', a.generator, '--build-type', a.build_type]
def objects():
    return {str(x.relative_to(ws)): x.stat().st_mtime_ns
            for x in (ws / 'build').rglob('*.o')}
before = objects()
start = time.monotonic()
with (out / f'{a.label}.log').open('w') as log:
    log.write(json.dumps({'cwd': str(ws), 'command': cmd, 'jobs': a.jobs}) + '\n')
    log.flush()
    result = subprocess.run(cmd, cwd=ws, env=env, stdout=log, stderr=subprocess.STDOUT)
elapsed = time.monotonic() - start
after = objects()
usage = resource.getrusage(resource.RUSAGE_CHILDREN)
record = dict(label=a.label, wall_seconds=elapsed, returncode=result.returncode,
              clean=a.clean, jobs=a.jobs, builder=a.builder, generator=a.generator, build_type=a.build_type, command=cmd, workspace=str(ws),
              cpu_user_seconds=usage.ru_utime, cpu_system_seconds=usage.ru_stime,
              max_child_rss_kb=usage.ru_maxrss,
              rebuilt_objects=[k for k,v in after.items() if before.get(k) != v],
              platform=platform.platform(), cpu_count=os.cpu_count(), cpu_affinity=sorted(os.sched_getaffinity(0)),
              timestamp_utc=time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime()))
record['git_head'] = subprocess.check_output(['git','rev-parse','HEAD'],cwd=ws,text=True).strip()
record['git_diff'] = subprocess.check_output(['git','diff'],cwd=ws,text=True)
for pkg in ('drdds','s10_sdk_deploy','combined'):
    for name in ('compile_commands.json','.ninja_log','CMakeCache.txt'):
        src = ws / 'build' / pkg / name
        if src.exists(): shutil.copy2(src, out / f'{a.label}-{pkg}-{name.lstrip(".")}')
exe = ws / 'install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy'
if a.builder == 'combined': exe = ws / 'install/combined/lib/s10_sdk_deploy/rl_deploy'
if exe.exists(): record['binary_sha256'] = hashlib.sha256(exe.read_bytes()).hexdigest()
if result.returncode == 0:
    built = ws / ('build/combined/s10_sdk_deploy/rl_deploy' if a.builder == 'combined' else 'build/s10_sdk_deploy/rl_deploy')
    record['build_binary_sha256'] = hashlib.sha256(built.read_bytes()).hexdigest()
    record['installed_matches_build'] = record['build_binary_sha256'] == record.get('binary_sha256')
    if not record['installed_matches_build']:
        record['returncode'] = 1
(out / f'{a.label}.json').write_text(json.dumps(record,ensure_ascii=False,indent=2))
print(json.dumps({k:v for k,v in record.items() if k not in ('git_diff','command','rebuilt_objects')},indent=2),flush=True)
print('rebuilt_objects',len(record['rebuilt_objects']),flush=True)
raise SystemExit(record['returncode'])
