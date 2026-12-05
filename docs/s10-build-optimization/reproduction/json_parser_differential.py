"""Raw-byte differential: published nlohmann adapter versus production parser."""
import json, os, random, subprocess, time
from pathlib import Path
from validation_paths import ROOT, WS, OUT
previous=Path(os.environ['S10_PREVIOUS_WORKSPACE']).resolve()
out=OUT/'json_parser';out.mkdir(parents=True,exist_ok=True)
cases=[]
def packet(items=b'{}',typ=b'1048577',cmd=b'1048578'):
    return b'{"PatrolDevice":{"Items":'+items+b',"Type":'+typ+b',"Command":'+cmd+b'}}'
def add(b):cases.append(b)
valid=packet(b'{"X":1,"Y":2,"KeyList":["G12_KEY_C"]}')
for prefix in [b'',b'\xef\xbb\xbf',b' ',b'\t\r\n',b'\0',b'\xef\xbb']:
    for suffix in [b'',b' ',b'\0',b'\0junk',b' junk',b'{}',b'\t\n',b'\xef\xbb\xbf']:add(prefix+valid+suffix)
for raw in [b'',b'null',b'[]',b'{}',b'{',b'[',b'NaN',b'Infinity',b'"\xff"'] : add(raw)
nums=[b'0',b'-0',b'0.0',b'-0.0',b'1e-999',b'-1e-999',b'1e999',b'18446744073709551615',b'18446744073709551616',b'-9223372036854775808',b'-9223372036854775809',b'1.7976931348623157e308',b'1.7976931348623159e308',b'5e-324',b'2.2250738585072011e-308',b'01',b'+1',b'.5',b'1.',b'0x01',b'1e+1',b'1e',b'1e-']
r=random.Random(60206)
for _ in range(3000):
    nums.append((str(r.randrange(-10**20,10**20))+'.'+str(r.randrange(10**17))+'e'+str(r.randrange(-340,310))).encode())
for n in nums:
    add(packet(b'{"X":'+n+b',"Y":'+n+b',"Yaw":'+n+b'}'))
    if n in nums[:23]: add(packet(typ=n));add(packet(cmd=n))
strings=[b'""',b'"\\u0000"',b'"a\\u0000b"',b'"\\ud83d\\ude80"',b'"\\ud800"',b'"\\udc00"',b'"\\ud800\\ud800"',b'"\xf0\x9f\x9a\x80"',b'"\xc0\xaf"',b'"\xed\xa0\x80"',b'"\xff"',b'"\x00"',b'"\x1f"',b'"\\x00"',b'"\\/\\b\\f\\n\\r\\t"']
for s in strings:add(packet(b'{"KeyList":['+s+b']}'))
for v in [b'null',b'true',b'false',b'1',b'1.5',b'[]',b'{}']:
    add(packet(b'{"KeyList":["a",'+v+b']}'));add(packet(v))
for depth in [1,10,100,1000]:add(packet(b'{"ignored":'+b'['*depth+b'0'+b']'*depth+b'}'))
for _ in range(4000):
    b=bytearray(valid)
    for _ in range(r.randrange(1,5)):
        i=r.randrange(len(b))
        action=r.randrange(3)
        if action==0:b[i]=r.randrange(256)
        elif action==1:del b[i]
        else:b[i:i]=bytes([r.randrange(256)])
    add(bytes(b))
for key in [b'PatrolDevice',b'Items',b'Type',b'Command',b'X',b'Y',b'KeyList']:
    for values in [(b'null',b'{}'),(b'0',b'1048577'),(b'[]',b'["a"]')]:
        pair=b'"'+key+b'":'+values[0]+b',"'+key+b'":'+values[1]
        if key==b'PatrolDevice':add(b'{'+pair+b'}')
        elif key in [b'Items',b'Type',b'Command']:add(valid[:-2]+b','+pair+b'}}')
        else:add(packet(b'{'+pair+b'}'))
text=''.join(b.hex()+'\n' for b in cases)
(out/'cases.hex').write_text(text)
records={};compile_times={}
for name,ws in [('previous',previous),('candidate',WS)]:
    sdk=ws/'src/S10_sdk_deploy'
    cmd=['c++','-std=c++17','-O3','-DNDEBUG','-w','-I'+str(sdk/'interface/user_command'),'-I'+str(sdk/'include/utils'),str(ROOT/'json_parser_probe.cpp'),str(sdk/'interface/user_command/gamepad_json_parse.cpp'),'-o',str(out/name)]
    start=time.monotonic();subprocess.run(cmd,check=True);compile_times[name]=time.monotonic()-start
    p=subprocess.run([str(out/name)],input=text,text=True,errors="backslashreplace",capture_output=True,check=True)
    (out/(name+'.stdout')).write_text(p.stdout);(out/(name+'.stderr')).write_text(p.stderr)
    records[name]=p.stdout.splitlines();assert len(records[name])==len(cases)
diffs=[dict(case=i,input_hex=cases[i].hex(),previous=a,candidate=b) for i,(a,b) in enumerate(zip(records['previous'],records['candidate'])) if a!=b]
result=dict(cases=len(cases),compile_seconds=compile_times,differences=diffs,equal=not diffs)
(out/'result.json').write_text(json.dumps(result,indent=2))
print(json.dumps({**result,'differences':diffs[:12]},indent=2));assert not diffs
