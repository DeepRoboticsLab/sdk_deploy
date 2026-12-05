import argparse,json,shlex,subprocess,time,resource
from pathlib import Path
parser=argparse.ArgumentParser();parser.add_argument('--workspace',type=Path,default=Path('sdk_candidate'));parser.add_argument('--output',type=Path,default=Path('json_container_results'));args=parser.parse_args()
root=args.workspace.resolve();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
database=root/'build/s10_sdk_deploy/compile_commands.json'
if not database.exists():database=root/'build/combined/compile_commands.json'
db=json.loads(database.read_text())
row=next(r for r in db if r['file'].endswith('/gamepad_json_parse.cpp'))
cmd=shlex.split(row['command'])
original=Path(row['file']).read_text()
reports=[]
for i in range(3):
 for label in (['map','ordered'] if i%2==0 else ['ordered','map']):
  source=out/(label+'.cpp');source.write_text(original if label=='map' else original.replace('using json = nlohmann::json;','using json = nlohmann::ordered_json;'))
  call=cmd.copy();call[call.index('-o')+1]=str(out/(label+'.o'));call[call.index('-c')+1]=str(source)
  start=time.monotonic();before=resource.getrusage(resource.RUSAGE_CHILDREN)
  subprocess.run(call,cwd=root,check=True)
  after=resource.getrusage(resource.RUSAGE_CHILDREN)
  reports.append(dict(round=i+1,variant=label,wall=time.monotonic()-start,user=after.ru_utime-before.ru_utime,system=after.ru_stime-before.ru_stime))
print(json.dumps(reports,indent=2));(out/'result.json').write_text(json.dumps(reports,indent=2))
