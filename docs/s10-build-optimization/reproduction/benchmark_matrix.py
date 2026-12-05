#!/usr/bin/env python3
"""Interleave original, same-entry colcon, and unified Make builds, three rounds."""
import argparse, json, os, shutil, subprocess, sys
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--baseline',type=Path,default=Path('sdk_deploy'));p.add_argument('--optimized',type=Path,default=Path('sdk_candidate'));p.add_argument('--output',type=Path,default=Path('evidence/make_final'));p.add_argument('--repeats',type=int,default=3);p.add_argument('--jobs',type=int,default=8);p.add_argument('--platform',default='x86',choices=['x86','arm']);a=p.parse_args()
script=Path(__file__).with_name('benchmark.py')
base=a.baseline/'src/S10_sdk_deploy/run_policy/s10_policy_runner.hpp';gain=a.optimized/'src/S10_sdk_deploy/run_policy/policy_gains.cpp'
b0=base.read_text();g0=gain.read_text();assert 'Vec4f(80, 80, 80, 0.)' in b0 and '80.0f' in g0
base_new=b0.replace('Vec4f(80, 80, 80, 0.)','Vec4f(81, 81, 81, 0.)').replace('Vec4f(2, 2, 2, 0.8)','Vec4f(2.1, 2.1, 2.1, 0.8)')
gain_new=g0.replace('80.0f','81.0f').replace('2.0f','2.1f')
def run(ws,label,builder,clean=False):
 cmd=[sys.executable,str(script),'--workspace',str(ws),'--output',str(a.output),'--label',label,'--jobs',str(a.jobs),'--platform',a.platform,'--builder',builder,'--generator','Unix Makefiles','--build-type','default']
 if clean:cmd+=['--clean']
 print('RUNNING',label,flush=True);subprocess.run(cmd,check=True)
try:
 for i in range(1,a.repeats+1):
  # Rotate optimized flow order; each has an independent clean build.
  variants=[('baseline',a.baseline,'colcon'),('colcon',a.optimized,'colcon'),('unified',a.optimized,'combined')]
  if i%2==0:variants[1:]=reversed(variants[1:])
  for name,ws,builder in variants:
   base.write_text(b0);gain.write_text(g0)
   for pkg in ['S10_sdk_deploy','drdds']:
    for f in (ws/'src'/pkg).rglob('*'):
     if f.is_file() and f.suffix in {'.h','.hpp','.cpp','.c','.msg','.srv','.txt','.cmake'}:f.read_bytes()
   run(ws,f'{name}-full-{i}',builder,True)
   if name=='baseline':base.write_text(base_new)
   else:gain.write_text(gain_new)
   run(ws,f'{name}-incremental-{i}',builder)
finally:
 base.write_text(b0);gain.write_text(g0)
print('Sources restored; rebuild the desired default-gain binary before running.',flush=True)
