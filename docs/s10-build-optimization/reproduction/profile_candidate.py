import json
from pathlib import Path
import shlex
import subprocess
import time

root=Path(__file__).resolve().parent
commands=json.loads((root/'sdk_candidate/build/combined/compile_commands.json').read_text())
out=root/'evidence/ros-profile';out.mkdir(exist_ok=True)
summary={}
for name in ('robot_factory.cpp','ros_transport.cpp'):
    entry=next(e for e in commands if e['file'].endswith('/'+name))
    command=shlex.split(entry['command']);command[command.index('-o')+1]=str(out/(name+'.o'))
    command+=['-ftime-report']
    start=time.monotonic()
    with (out/(name+'.log')).open('w') as log:
        subprocess.run(command,cwd=entry['directory'],stdout=log,stderr=subprocess.STDOUT,check=True)
    summary[name]={'wall_seconds':time.monotonic()-start,'command':command}
(out/'candidate.json').write_text(json.dumps(summary,indent=2))
print({k:v['wall_seconds'] for k,v in summary.items()})
