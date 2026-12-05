"""Compare the original and refactored production GamepadInterface."""
import json
from pathlib import Path
import subprocess
import re

from validation_paths import ROOT, OUT as EVIDENCE, WS, BASELINE, SDK_BUILD
OUT = EVIDENCE/'gamepad'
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
# Deterministic boundary and duplicate-key coverage for the production protocol parser.
import random
rng=random.Random(20261205)
for raw in ['{"PatrolDevice":{"Items":{},"Type":1048577,"Command":1048578}} trailing',
            '{"PatrolDevice":{"Items":{"KeyList":["\\ud800"]},"Type":1048581,"Command":1048578}}',
            '{"PatrolDevice":{"Items":{"KeyList":["\\ud83d\\ude80","\\u0000"]},"Type":1048581,"Command":1048578}}']:
    add(raw)
values=[None,True,False,0,-1,2**31,2**32+1048577,2**63-1,2**64-1,-2**63,
        1.25,-0.0,1e37,1e-37,'G12_KEY_C','未知键',[],[1],{}, {'X':3}]
for _ in range(600):
    obj={k:rng.choice(values) for k in rng.sample(['X','Y','Yaw','KeyList','ignored'],rng.randrange(6))}
    if rng.random()<.4:obj['KeyList']=[rng.choice(values) for _ in range(rng.randrange(5))]
    add(packet(obj,kind=rng.choice([1048577,1048581,1048676,2**32+1048581,True,None,1.0]),
               command=rng.choice([1048578,5,2**32+1048578])),state=rng.choice([0,1,2,4,6]))
for field in ['PatrolDevice','Items','Type','Command','X','Y','Yaw','KeyList']:
    for first,second in [(1,{}),({},None),([],['G12_KEY_C']),(['G12_KEY_D',3],['G12_KEY_C']),
                         (['G12_KEY_C'],[['G12_KEY_D']]),(0,1048581),(1048581,0)]:
        pair=json.dumps(field)+':'+json.dumps(first)+','+json.dumps(field)+':'+json.dumps(second)
        if field=='PatrolDevice':raw='{'+pair+'}'
        elif field in ['Items','Type','Command']:
            raw='{"PatrolDevice":{"Items":{"X":1,"Y":2},"Type":1048577,"Command":1048578,'+pair+'}}'
        else:raw='{"PatrolDevice":{"Items":{"X":1,"Y":2,'+pair+'},"Type":1048581,"Command":1048578}}'
        add(raw)
input_text='\n'.join(cases)+'\n'
(OUT/'cases.txt').write_text(input_text)
records={}
for label,workspace in [('baseline',BASELINE),('optimized',WS)]:
    source=ROOT/workspace/'src/S10_sdk_deploy'
    cmd=['c++','-std=c++17','-O3','-DNDEBUG','-w',str(ROOT/'gamepad_probe.cpp')]
    for directory in ['interface','interface/user_command','interface/network','include/types',
                      'include/utils','third_party/eigen','third_party/gamepad/include']:
        cmd+=['-I',str(source/directory)]
    if label=='optimized':
        cmd += [str(SDK_BUILD/'interface/libinterface.a')]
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
