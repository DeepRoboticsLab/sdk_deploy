"""Interleave three baseline/optimized clean+incremental pairs on one host."""
import argparse
from pathlib import Path
import subprocess
import sys
import shutil

p=argparse.ArgumentParser()
p.add_argument('--baseline',type=Path,default=Path('sdk_deploy'))
p.add_argument('--optimized',type=Path,default=Path('sdk_optimized'))
p.add_argument('--output',type=Path,default=Path('evidence/final'))
p.add_argument('--optimized-builder',choices=['colcon','combined'],default='colcon')
p.add_argument('--jobs',type=int,default=8)
p.add_argument('--repeats',type=int,default=3)
p.add_argument('--platform',default='x86',choices=['x86','arm'])
p.add_argument('--generator', choices=['Ninja','Unix Makefiles'],default='Unix Makefiles')
p.add_argument('--build-type', choices=['Release','default'],default='default')
a=p.parse_args()
script=Path(__file__).with_name('benchmark.py')
baseline=a.baseline/'src/S10_sdk_deploy/run_policy/s10_policy_runner.hpp'
optimized=a.optimized/'src/S10_sdk_deploy/run_policy/policy_gains.cpp'
original=subprocess.check_output(['git','show','HEAD:src/S10_sdk_deploy/run_policy/s10_policy_runner.hpp'],cwd=a.baseline,text=True)
opt_default=optimized.read_text().replace('81.0f','80.0f').replace('2.1f','2.0f')

def prewarm(ws):
    # The benchmark uses warm filesystem caches and no compiler-result cache.
    for package in ('S10_sdk_deploy','drdds'):
        for f in (ws/'src'/package).rglob('*'):
            if f.is_file() and f.suffix in {'.h','.hpp','.cpp','.c','.msg','.srv','.txt','.cmake'}:
                f.read_bytes()

try:
    for i in range(1,a.repeats+1):
        for name,ws in [('baseline',a.baseline),('optimized',a.optimized)]:
            baseline.write_text(original)
            optimized.write_text(opt_default)
            prewarm(ws)
            for phase in ('full','incremental'):
                if phase=='incremental':
                    if name=='baseline':
                        baseline.write_text(original.replace('Vec4f(80, 80, 80, 0.)','Vec4f(81, 81, 81, 0.)').replace('Vec4f(2, 2, 2, 0.8)','Vec4f(2.1, 2.1, 2.1, 0.8)'))
                    else:
                        optimized.write_text(opt_default.replace('80.0f','81.0f').replace('2.0f','2.1f'))
                label=f'{name}-{phase}-{i}'
                cmd=[sys.executable,str(script),'--workspace',str(ws),'--output',str(a.output),
                     '--label',label,'--jobs',str(a.jobs),'--platform',a.platform,
                     '--generator',a.generator,'--build-type',a.build_type]
                if name=='optimized': cmd += ['--builder',a.optimized_builder]
                if phase=='full': cmd.append('--clean')
                print('RUNNING',label,flush=True)
                subprocess.run(cmd,check=True)
                if i==1:
                    dst=a.output/'binaries';dst.mkdir(parents=True,exist_ok=True)
                    prefix = 'combined' if name=='optimized' and a.optimized_builder=='combined' else 's10_sdk_deploy'
                    shutil.copy2(ws/f'install/{prefix}/lib/s10_sdk_deploy/rl_deploy',dst/label)
finally:
    baseline.write_text(original)
    optimized.write_text(opt_default)
print('All benchmark pairs finished; source gains restored to defaults.',flush=True)
