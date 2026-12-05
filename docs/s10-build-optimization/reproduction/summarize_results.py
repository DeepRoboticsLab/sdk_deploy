import csv
import json
from pathlib import Path
import statistics
import argparse

p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=Path('evidence/final'))
root=p.parse_args().root
groups={}
rows=[]
for version in ['baseline','optimized']:
    for phase in ['full','incremental']:
        records=[json.loads((root/f'{version}-{phase}-{i}.json').read_text()) for i in range(1,4)]
        assert all(r['returncode']==0 and r['jobs']==8 for r in records)
        times=[r['wall_seconds'] for r in records]
        groups[f'{version}_{phase}']=dict(seconds=times,median=statistics.median(times),
                                         minimum=min(times),maximum=max(times),
                                         objects=[len(r['rebuilt_objects']) for r in records])
        for i,r in enumerate(records,1):
            rows.append([version,phase,i,r['wall_seconds'],len(r['rebuilt_objects']),r['returncode']])
for phase,threshold in [('full',.2),('incremental',.1)]:
    base=groups['baseline_'+phase]['median'];opt=groups['optimized_'+phase]['median']
    groups[phase+'_comparison']=dict(ratio=opt/base,speedup=base/opt,reduction=1-opt/base,
                                     target_seconds=base*threshold,pass_target=opt/base<=threshold)
(root/'summary.json').write_text(json.dumps(groups,indent=2))
with (root/'measurements.csv').open('w') as f:
    w=csv.writer(f);w.writerow(['version','scenario','trial','wall_seconds','rebuilt_objects','return_code']);w.writerows(rows)
print(json.dumps(groups,indent=2))
