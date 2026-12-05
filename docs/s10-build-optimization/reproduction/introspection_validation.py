import json
from pathlib import Path
import subprocess
from validation_build import ROOT, BUILD, build_client
out=ROOT/'evidence/validation_v2/introspection';out.mkdir(parents=True,exist_ok=True)
probe=build_client(ROOT/'introspection_probe.cpp',out/'probe')
names=sorted(p.stem for p in (ROOT/'sdk_candidate/src/drdds/msg').glob('*.msg'))
names += ['StdSrvInt32_Request','StdSrvInt32_Response']
libraries={'baseline':ROOT/'sdk_deploy/install/drdds/lib/libdrdds__rosidl_typesupport_introspection_cpp.so',
           'optimized':ROOT/'sdk_candidate/install/combined/lib/libdrdds__rosidl_typesupport_introspection_cpp.so'}
results={}
for label,library in libraries.items():
    text=subprocess.check_output([str(probe),str(library),*names],text=True)
    (out/f'{label}.txt').write_text(text);results[label]=text
assert results['baseline']==results['optimized'],'introspection metadata changed'
summary={'message_types':len(names),'service_types':1,'metadata_equal':True,
         'checks':['nested members','field names/types','offsets/sizes','array accessors','init/fini','service request/response']}
(out/'result.json').write_text(json.dumps(summary,indent=2));print(summary)
