import argparse
from pathlib import Path
import subprocess
import platform

p = argparse.ArgumentParser()
p.add_argument('workspace',type=Path)
p.add_argument('output',type=Path)
p.add_argument('--platform',choices=['x86','arm'],default='arm' if platform.machine() in ('aarch64','arm64') else 'x86')
a = p.parse_args()
r = a.workspace.resolve() / 'src/S10_sdk_deploy'
cmd = ['c++','-std=c++17','-O3','-DNDEBUG','-w',str(Path(__file__).with_name('policy_probe.cpp'))]
for sub in ['include/types','include/utils','run_policy','third_party/eigen',f'third_party/onnxruntime/{a.platform}/include']:
    cmd += ['-I', str(r/sub)]
if (r/'support/common_types.cpp').exists(): cmd += [str(r/'support/common_types.cpp')]
if (r/'run_policy/policy_gains.cpp').exists(): cmd += [str(r/'run_policy/policy_gains.cpp')]
cmd += ['-L'+str(r/f'third_party/onnxruntime/{a.platform}/lib'),'-lonnxruntime','-pthread',
        '-Wl,-rpath,'+str(r/f'third_party/onnxruntime/{a.platform}/lib'),'-o',str(a.output.resolve())]
subprocess.run(cmd,check=True)
