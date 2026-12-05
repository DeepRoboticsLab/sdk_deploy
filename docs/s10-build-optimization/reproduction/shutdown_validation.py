from pathlib import Path
import json,subprocess
from validation_paths import WS,OUT,ROOT
out=OUT/'shutdown';out.mkdir(exist_ok=True)
root=WS/'src/S10_sdk_deploy'
subprocess.run(['c++','-std=c++17','-O3','-DNDEBUG',str(ROOT/'shutdown_probe.cpp'),'-I'+str(root/'interface/network'),'-I'+str(root/'include/types'),'-pthread','-o',str(out/'probe')],check=True)
r=subprocess.run([str(out/'probe')],text=True,capture_output=True,check=True,timeout=5)
result=json.loads(r.stdout);result['exit_code']=r.returncode
(out/'result.json').write_text(json.dumps(result,indent=2));print(result)
