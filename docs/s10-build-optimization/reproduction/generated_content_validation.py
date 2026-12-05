"""Ensure every generated message binding is retained byte-for-byte."""
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parent
def manifest(base):
    result={}
    for directory in base.glob('rosidl_*'):
        if not directory.is_dir() or directory.name=='rosidl_adapter':continue
        for file in directory.rglob('*'):
            if file.is_file() and file.suffix in {'.h','.hpp','.c','.cpp','.py'}:
                result[str(file.relative_to(base))]=hashlib.sha256(file.read_bytes()).hexdigest()
    return result
before=manifest(root/'sdk_deploy/build/drdds')
after=manifest(root/'sdk_candidate/build/combined/drdds')
missing=sorted(before.keys()-after.keys());extra=sorted(after.keys()-before.keys())
changed=sorted(k for k in before.keys()&after.keys() if before[k]!=after[k])
result={'baseline_count':len(before),'optimized_count':len(after),
        'missing':missing,'extra':extra,'changed':changed,'equal':before==after}
(root/'evidence/validation_v2/generated_content.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2));assert before==after
