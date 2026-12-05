"""Real ONNX numerical comparison and gain-changing production rebuild."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import numpy as np

from validation_paths import ROOT, WS as ws, OUT, BUILDER, EXE, SDK_BUILD, GENERATOR, BUILD_TYPE, PLATFORM, BASELINE
parser=argparse.ArgumentParser()
parser.add_argument('--regenerate-baseline',action='store_true')
args=parser.parse_args()
reference_dir=ROOT/'evidence/probes'
if args.regenerate_baseline:
    reference_dir=OUT/'baseline-policy';reference_dir.mkdir(parents=True,exist_ok=True)
    source=BASELINE/'src/S10_sdk_deploy/run_policy/s10_policy_runner.hpp'
    baseline_original=source.read_text()
    try:
        for label,kp,kd in [('default',80,2),('modified',81,2.1)]:
            text=baseline_original
            if label=='modified':text=text.replace('Vec4f(80, 80, 80, 0.)','Vec4f(81, 81, 81, 0.)').replace('Vec4f(2, 2, 2, 0.8)','Vec4f(2.1, 2.1, 2.1, 0.8)')
            source.write_text(text)
            executable=reference_dir/('baseline-'+label)
            subprocess.run([sys.executable,str(ROOT/'build_probe.py'),str(BASELINE),str(executable),'--platform',PLATFORM],check=True)
            with (reference_dir/('baseline-'+label+'.csv')).open('w') as f:
                subprocess.run([str(executable),str(BASELINE/'src/S10_sdk_deploy/policy/policy.onnx'),str(kp),str(kd)],stdout=f,check=True)
    finally:source.write_text(baseline_original)
out=OUT/'policy';out.mkdir(parents=True,exist_ok=True)
gains=ws/'src/S10_sdk_deploy/run_policy/policy_gains.cpp';original=gains.read_text()
results={}
def build(label):
    with (out/f'{label}-build.log').open('w') as log:
        subprocess.run([sys.executable,str(ROOT/'benchmark.py'),'--workspace',str(ws),'--output',str(out),'--label',label,'--builder',BUILDER,'--generator',GENERATOR,'--build-type',BUILD_TYPE,'--platform',PLATFORM],stdout=log,stderr=subprocess.STDOUT,check=True)
try:
    for label,kp,kd in [('default',80,2),('modified',81,2.1)]:
        source=original.replace('80.0f',f'{kp:.1f}f').replace('2.0f',f'{kd:.1f}f');gains.write_text(source)
        executable=out/('probe-'+label)
        subprocess.run([sys.executable,str(ROOT/'build_probe.py'),str(ws),str(executable),'--platform',PLATFORM],check=True)
        csv=out/(label+'.csv')
        with csv.open('w') as output:
            subprocess.run([str(executable),str(ws/'src/S10_sdk_deploy/policy/policy.onnx'),str(kp),str(kd)],stdout=output,check=True)
        reference=np.loadtxt(reference_dir/f'baseline-{label}.csv',delimiter=',')
        actual=np.loadtxt(csv,delimiter=',')
        assert reference.shape==actual.shape and np.isfinite(actual).all()
        error=float(np.max(np.abs(reference-actual)))
        assert error==0,error
        build(label)
        binary=out/('rl_deploy-'+label)
        shutil.copy2(EXE,binary)
        installed_hash=hashlib.sha256(binary.read_bytes()).hexdigest()
        built_hash=hashlib.sha256((SDK_BUILD/'rl_deploy').read_bytes()).hexdigest()
        assert installed_hash==built_hash
        results[label]={'steps':400,'joints':16,'compared_outputs':32000,
                        'max_absolute_difference':error,'all_finite':True,'expected_kp':kp,'expected_kd':kd,
                        'installed_matches_build':True,'binary_sha256':installed_hash}
    assert results['default']['binary_sha256']!=results['modified']['binary_sha256']
finally:
    gains.write_text(original);build('restore-default')
(out/'result.json').write_text(json.dumps(results,indent=2));print(json.dumps(results,indent=2))
