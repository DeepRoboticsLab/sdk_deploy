"""Compare the original and refactored production GamepadInterface."""
import json
from pathlib import Path
import subprocess
import re

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'evidence/validation_v2/gamepad'
OUT.mkdir(parents=True, exist_ok=True)
cases = []
def add(payload, state=0, ip='127.0.0.1'):
    if not isinstance(payload, str): payload = json.dumps(payload, ensure_ascii=False, separators=(',', ':'))
    cases.append(f'{state}|{ip}|{payload}')
def packet(items, kind=1048577, command=1048578):
    return {'PatrolDevice': {'Items': items, 'Type': kind, 'Command': command}}
for bad in ['', '{', 'null', '[]', '12', '{}', '{"PatrolDevice":null}', '{"PatrolDevice":{}}']:
    add(bad)
for items in [None, [], {}, {'X':1}, {'Y':2}, {'X':1,'Y':2}, {'X':-0.5,'Y':0.2,'Yaw':-0.3},
              {'X':'1','Y':False,'Yaw':[]}, {'X':1e30,'Y':-1e30,'Yaw':3},
              {'X':1e300,'Y':-1e300}, {'KeyList':['G12_KEY_C']}]:
    add(packet(items))
add('{"PatrolDevice":{"Items":{"X":1,"X":2,"Y":3},"Type":1048577,"Command":1048578}}')
add('{"PatrolDevice":{"Items":{"X":1e999,"Y":3},"Type":1048577,"Command":1048578}}')
for t in ['bad', 1.5, None, -1, 999, 2**64-1]: add(packet({}, kind=t))
for c in ['bad', 1.5, None, -1, 999, 2**64-1]: add(packet({}, command=c))
for state in [0,1,2,4,6]:
    for keys in [['G12_KEY_C'],['G12_KEY_A'],['G12_KEY_B'],['G12_KEY_D'],[],['未知键'],
                 ['G12_KEY_C','G12_KEY_A'],['G12_KEY_C',7],['G12_KEY_D',None]]:
        add(packet({'KeyList':keys},kind=1048581),state)
for items in [None,{}, {'KeyList':None},{'KeyList':'G12_KEY_D'},{'KeyList':[True]}]:
    add(packet(items,kind=1048581))
add(packet({},kind=1048676,command=5))
add(packet({'X':0.3,'Y':0.2}),ip='127.0.0.2')
input_text='\n'.join(cases)+'\n'
(OUT/'cases.txt').write_text(input_text)
records={}
for label,workspace in [('baseline','sdk_deploy'),('optimized','sdk_candidate')]:
    source=ROOT/workspace/'src/S10_sdk_deploy'
    cmd=['c++','-std=c++17','-O3','-DNDEBUG','-w',str(ROOT/'gamepad_probe.cpp')]
    for directory in ['interface','interface/user_command','interface/network','include/types',
                      'include/utils','third_party/eigen','third_party/gamepad/include']:
        cmd+=['-I',str(source/directory)]
    if label=='optimized':
        cmd += [str(ROOT/workspace/'build/combined/s10_sdk_deploy/interface/libinterface.a')]
    cmd+=['-pthread','-o',str(OUT/label)]
    subprocess.run(cmd,check=True)
    result=subprocess.run([str(OUT/label)],input=input_text,text=True,capture_output=True,check=True)
    (OUT/f'{label}.log').write_text(result.stdout+'\nSTDERR:\n'+result.stderr)
    rows=[]
    for line in re.findall(r'RESULT\|[^\n]*', result.stdout):
        row=line.split('|')[1:]
        response=bytes.fromhex(row[5]).decode()
        try:
            response=json.loads(response)
            response.get('PatrolDevice',{}).pop('Time',None)
        except (json.JSONDecodeError,AttributeError): pass
        row[5]=response
        rows.append(row)
    assert len(rows)==len(cases),(label,len(rows),len(cases))
    records[label]=rows
differences=[{'case':i,'input':cases[i],'baseline':b,'optimized':o}
             for i,(b,o) in enumerate(zip(records['baseline'],records['optimized'])) if b!=o]
summary={'case_count':len(cases),'differences':differences,'equal':not differences,
         'coverage':['JSON envelope/errors','axes/types/overflow','all motion states/key mappings',
                     'malformed key arrays','heartbeat','peer IP conflict','binary header roundtrip']}
(OUT/'result.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
print(json.dumps(summary,ensure_ascii=False,indent=2))
assert not differences
