"""Differential check of the configuration-only ament path fast path."""
from pathlib import Path
import itertools, json, random, subprocess
from validation_paths import OUT, WS, BUILD
r=random.Random(42)
paths=['/','a','a/..','./x','../x','/a//b','/a/../b','/a/.','/a/','//a', '/a:b', '/a\\b']
parts=['x','foo','bar','.','..','','a b','é','a:b','a\\b']
for _ in range(2500):paths.append(('/' if r.random()<.8 else '')+'/'.join(r.choices(parts,k=r.randrange(1,10))))
paths=[x for x in paths if x]
# Exhaustive short absolute paths include root collapse, repeated separators,
# leading parent components, spaces, and UTF-8; random tests retain fallbacks.
paths += ['/'+'/'.join(p) for depth in range(1,5)
          for p in itertools.product(['x','.','..','','a b','é'], repeat=depth)]
script=OUT/'normalize.cmake'
cache=(BUILD/'CMakeCache.txt').read_text()
ament_dir=next(line.split('=',1)[1] for line in cache.splitlines() if line.startswith('ament_cmake_core_DIR:'))
script.write_text('cmake_minimum_required(VERSION 3.16)\nset(ament_cmake_core_DIR "'+ament_dir+'")\ninclude("${ament_cmake_core_DIR}/core/normalize_path.cmake")\ninclude("'+str(WS/'cmake/FastNormalize.cmake')+'")\n'+''.join('normalize_path(a [==['+p+']==])\ns10_original_normalize_path(b [==['+p+']==])\nif(NOT a STREQUAL b)\nmessage(FATAL_ERROR "path differs: ${a} / ${b}")\nendif()\n' for p in paths))
subprocess.run(['cmake','-P',str(script)],cwd=OUT,check=True)
result={'cases':len(paths),'equal':True}
(OUT/'normalize.json').write_text(json.dumps(result,indent=2));print(result)
