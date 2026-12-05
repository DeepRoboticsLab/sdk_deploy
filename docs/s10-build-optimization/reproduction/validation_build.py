"""Build validation clients with exactly the installed candidate's flags/libs."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess

from validation_paths import ROOT, BUILD, SDK_BUILD
def build_client(source, output, definitions=(), extra_libraries=()):
    source, output = Path(source).resolve(), Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    database = json.loads((BUILD/'compile_commands.json').read_text())
    entry = next(e for e in database if e['file'].endswith('/main.cpp'))
    cmd = shlex.split(entry['command'])
    cmd[cmd.index('-o')+1] = str(output)+'.o'
    cmd[cmd.index('-c')+1] = str(source)
    cmd += list(definitions)
    subprocess.run(cmd, cwd=entry['directory'], check=True)
    if (BUILD/'build.ninja').exists():
        commands = subprocess.check_output(['ninja','-t','commands','rl_deploy'],cwd=BUILD,text=True)
        link = shlex.split(commands.strip().splitlines()[-1])
        assert link[:2]==[':', '&&'] and link[-2:]==['&&',':']
        link=link[2:-2]
        link_cwd=BUILD
    else:
        link=shlex.split((SDK_BUILD/'CMakeFiles/rl_deploy.dir/link.txt').read_text())
        link_cwd=SDK_BUILD
    link[link.index('-o')+1]=str(output)
    main=next(i for i,v in enumerate(link) if v.endswith('main.cpp.o'))
    link[main]=str(output)+'.o'
    link += list(extra_libraries)
    subprocess.run(link,cwd=link_cwd,check=True)
    return output

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('source');p.add_argument('output');a=p.parse_args()
    build_client(a.source,a.output)
