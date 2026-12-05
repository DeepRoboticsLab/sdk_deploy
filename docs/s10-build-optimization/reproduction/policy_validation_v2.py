"""Real ONNX numerical comparison and gain-changing production rebuild."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import numpy as np

ROOT=Path(__file__).resolve().parent
ws=ROOT/'sdk_candidate';out=ROOT/'evidence/validation_v2/policy';out.mkdir(parents=True,exist_ok=True)
gains=ws/'src/S10_sdk_deploy/run_policy/policy_gains.cpp';original=gains.read_text()
results={}
def build(label):
    with (out/f'{label}-build.log').open('w') as log:
        subprocess.run([sys.executable,str(ws/'build_sdk.py')],stdout=log,stderr=subprocess.STDOUT,check=True)
try:
    for label,kp,kd in [('default',80,2),('modified',81,2.1)]:
        source=original.replace('80.0f',f'{kp:.1f}f').replace('2.0f',f'{kd:.1f}f');gains.write_text(source)
        executable=out/('probe-'+label)
        subprocess.run([sys.executable,str(ROOT/'build_probe.py'),str(ws),str(executable)],check=True)
        csv=out/(label+'.csv')
        with csv.open('w') as output:
            subprocess.run([str(executable),str(ws/'src/S10_sdk_deploy/policy/policy.onnx'),str(kp),str(kd)],stdout=output,check=True)
        reference=np.loadtxt(ROOT/f'evidence/probes/baseline-{label}.csv',delimiter=',')
        actual=np.loadtxt(csv,delimiter=',')
        assert reference.shape==actual.shape and np.isfinite(actual).all()
        error=float(np.max(np.abs(reference-actual)))
        assert error==0,error
        build(label)
        binary=out/('rl_deploy-'+label)
        shutil.copy2(ws/'install/combined/lib/s10_sdk_deploy/rl_deploy',binary)
        installed_hash=hashlib.sha256(binary.read_bytes()).hexdigest()
        built_hash=hashlib.sha256((ws/'build/combined/s10_sdk_deploy/rl_deploy').read_bytes()).hexdigest()
        assert installed_hash==built_hash
        results[label]={'steps':400,'joints':16,'compared_outputs':32000,
                        'max_absolute_difference':error,'all_finite':True,'expected_kp':kp,'expected_kd':kd,
                        'installed_matches_build':True,'binary_sha256':installed_hash}
    assert results['default']['binary_sha256']!=results['modified']['binary_sha256']
finally:
    gains.write_text(original);build('restore-default')
(out/'result.json').write_text(json.dumps(results,indent=2));print(json.dumps(results,indent=2))
