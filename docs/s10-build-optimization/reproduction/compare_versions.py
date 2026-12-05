import argparse,subprocess,sys,json,statistics
from pathlib import Path
parser=argparse.ArgumentParser();parser.add_argument('--previous',default='sdk_v4');parser.add_argument('--candidate',default='sdk_v5');parser.add_argument('--output',type=Path,default=Path('evidence/v5/version_comparison'));args=parser.parse_args()
out=args.output;out.mkdir(parents=True,exist_ok=True)
script=Path(__file__).with_name('benchmark.py')
if not script.exists():script=Path('repro/benchmark.py')
for i in range(1,4):
 for name in (['v4','v5'] if i%2 else ['v5','v4']):
  with (out/f'{name}-{i}-driver.log').open('w') as log:
   subprocess.run([sys.executable,str(script),'--workspace',args.previous if name=='v4' else args.candidate,'--output',str(out),'--label',f'{name}-{i}','--clean','--builder','colcon'],stdout=log,stderr=subprocess.STDOUT,check=True)
  r=json.loads((out/f'{name}-{i}.json').read_text());print(name,i,r['wall_seconds'],flush=True)
summary={name:[json.loads((out/f'{name}-{i}.json').read_text())['wall_seconds'] for i in range(1,4)] for name in ('v4','v5')}
summary['medians']={n:statistics.median(summary[n]) for n in ('v4','v5')}
summary['ratio_v5_v4']=summary['medians']['v5']/summary['medians']['v4']
(out/'summary.json').write_text(json.dumps(summary,indent=2));print(summary)
