"""Summarize paired build data without selecting the fastest trial."""
import argparse,csv,json,re,statistics
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=Path('evidence/make_final_v4'));root=p.parse_args().root
versions=['baseline','colcon','unified'] if (root/'colcon-full-1.json').exists() else ['baseline','optimized']
groups={};rows=[];settings=set()
for version in versions:
 for phase in ['full','incremental']:
  paths=sorted([p for p in root.glob(f'{version}-{phase}-*.json') if re.fullmatch(fr'{version}-{phase}-\d+\.json',p.name)])
  records=[json.loads(p.read_text()) for p in paths];assert len(records)>=3
  assert all(r['returncode']==0 and r.get('installed_matches_build') for r in records)
  settings.update((r['generator'],r['build_type'],r['jobs']) for r in records)
  times=[r['wall_seconds'] for r in records]
  groups[f'{version}_{phase}']={'seconds':times,'median':statistics.median(times),'minimum':min(times),'maximum':max(times),'objects':[len(r['rebuilt_objects']) for r in records]}
  for i,r in enumerate(records,1):rows.append([version,phase,i,r['wall_seconds'],len(r['rebuilt_objects']),r['returncode']])
assert len(settings)==1,settings
for version in versions[1:]:
 for phase,ceiling in [('full',.2),('incremental',.1)]:
  b=groups['baseline_'+phase];o=groups[version+'_'+phase];assert len(b['seconds'])==len(o['seconds'])
  ratios=[x/y for x,y in zip(o['seconds'],b['seconds'])]
  groups[version+'_'+phase+'_comparison']={'ratio_of_medians':o['median']/b['median'],'speedup':b['median']/o['median'],'paired_ratios':ratios,'worst_paired_ratio':max(ratios),'target_seconds':b['median']*ceiling,'median_pass':o['median']/b['median']<=ceiling,'every_pair_pass':all(x<=ceiling for x in ratios)}
(root/'summary.json').write_text(json.dumps(groups,indent=2))
with (root/'measurements.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['version','scenario','trial','wall_seconds','rebuilt_objects','return_code']);w.writerows(rows)
print(json.dumps(groups,indent=2))
