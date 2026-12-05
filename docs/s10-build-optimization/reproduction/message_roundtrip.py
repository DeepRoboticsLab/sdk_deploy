"""Non-default serialization roundtrips for every drdds message/service type."""
import importlib
import inspect
import json
from pathlib import Path
import sys
from rosidl_parser.definition import BasicType, NamespacedType, AbstractNestedType, AbstractString
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import serialize_message, deserialize_message

def value(t):
    if isinstance(t,BasicType):
        if t.typename in ('boolean','bool'): return True
        if t.typename in ('float','double','long double'): return 1.25
        return 7
    if isinstance(t,AbstractString): return 'test'
    if isinstance(t,NamespacedType):
        return filled(get_message('/'.join((*t.namespaces,t.name))))
    if isinstance(t,AbstractNestedType):
        return [value(t.value_type) for _ in range(getattr(t,'size',3))]
    raise TypeError(t)

def filled(cls):
    obj=cls()
    for field,t in zip(obj.get_fields_and_field_types(),obj.SLOT_TYPES):
        setattr(obj,field,value(t))
    return obj

records=[]
for group in ('msg','srv'):
    module=importlib.import_module('drdds.'+group)
    for name in sorted(dir(module)):
        cls=getattr(module,name)
        if not inspect.isclass(cls): continue
        targets=[('',cls)] if group=='msg' else [('Request',cls.Request),('Response',cls.Response)]
        for suffix,c in targets:
            obj=filled(c)
            serialized=serialize_message(obj)
            restored=deserialize_message(serialized,c)
            assert restored==obj,(name,suffix)
            records.append(dict(type='/'.join(x for x in ['drdds',group,name,suffix] if x),
                                serialized_bytes=len(serialized),equal=True))
Path(sys.argv[1]).write_text(json.dumps(records,indent=2))
print('PASS',len(records),'populated message/service serialization roundtrips')
