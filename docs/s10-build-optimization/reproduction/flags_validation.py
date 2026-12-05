"""Verify baseline/candidate optimization levels and public ROSIDL C symbols."""
import json,shlex,subprocess
from pathlib import Path
from validation_paths import OUT,BASELINE,BUILD,DRDDS_BUILD,DRDDS_INSTALL

def flags(database,package):
 result=set()
 for row in json.loads(database.read_text()):
  a=shlex.split(row['command']);source=row['file']
  is_drdds='drdds' in Path(row['directory']).parts
  if (package=='drdds') != is_drdds:continue
  language='c++' if source.endswith(('.cpp','.cxx','.cc')) else 'c'
  result.add((language,tuple(x for x in a if x.startswith(('-O','-std=')) or x=='-DNDEBUG')))
 return sorted(result)
base_d=flags(BASELINE/'build/drdds/compile_commands.json','drdds')
base_s=flags(BASELINE/'build/s10_sdk_deploy/compile_commands.json','sdk')
opt_db=BUILD/'compile_commands.json'
opt_d=flags(DRDDS_BUILD/'compile_commands.json' if DRDDS_BUILD != BUILD/'drdds' else opt_db,'drdds')
opt_s=flags(opt_db,'sdk')
assert base_d==opt_d,(base_d,opt_d)
assert base_s==opt_s,(base_s,opt_s)
counts={}
for lib in sorted((BASELINE/'install/drdds/lib').glob('libdrdds*.so')):
 def symbols(p):
  text=subprocess.check_output(['nm','-D','--defined-only',str(p)],text=True)
  return {s.split()[-1] for s in text.splitlines() if s.split()[-1].startswith(('rosidl_','drdds__'))}
 before=symbols(lib);after=symbols(DRDDS_INSTALL/'lib'/lib.name)
 assert before==after,(lib.name,before-after,after-before)
 counts[lib.name]=len(before)
result={'optimization_and_language_flags_equal':True,'drdds':base_d,'sdk':base_s,'public_c_symbols_equal':True,'symbol_counts':counts}
(OUT/'flags_and_symbols.json').write_text(json.dumps(result,indent=2));print(result)
