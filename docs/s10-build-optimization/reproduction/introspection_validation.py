import json
from pathlib import Path
import subprocess
from validation_build import ROOT, BUILD, build_client
from validation_paths import OUT, WS, BASELINE, DRDDS_INSTALL
out=OUT/'introspection';out.mkdir(parents=True,exist_ok=True)
probe=build_client(ROOT/'introspection_probe.cpp',out/'probe')
names=sorted(p.stem for p in (WS/'src/drdds/msg').glob('*.msg'))
names += ['StdSrvInt32_Request','StdSrvInt32_Response']
libraries={'baseline':BASELINE/'install/drdds/lib/libdrdds__rosidl_typesupport_introspection_cpp.so',
           'optimized':DRDDS_INSTALL/'lib/libdrdds__rosidl_typesupport_introspection_cpp.so'}
results={}
for label,library in libraries.items():
    text=subprocess.check_output([str(probe),str(library),*names],text=True)
    (out/f'{label}.txt').write_text(text);results[label]=text
assert results['baseline']==results['optimized'],'introspection metadata changed'
summary={'message_types':len(names),'service_types':1,'metadata_equal':True,
         'checks':['nested members','field names/types','offsets/sizes','array accessors','init/fini','service request/response']}
(out/'result.json').write_text(json.dumps(summary,indent=2));print(summary)
