"""Exercise message dependency recovery and installation edge cases."""
import hashlib,json,os,subprocess,sys,time
from pathlib import Path
from validation_paths import WS,OUT,BUILD,DRDDS_BUILD,SDK_BUILD,EXE,BUILDER,PLATFORM,GENERATOR,BUILD_TYPE
out=OUT/'regeneration';out.mkdir(exist_ok=True,parents=True)
probe=WS/'src/drdds/msg/S10BuildProbe.msg'
nested=WS/'src/drdds/msg/S10BuildNested.msg'
service=WS/'src/drdds/srv/S10BuildService.srv'
assert not any(p.exists() for p in (probe,nested,service))
results={}
def build(label,clean=False):
 with (out/('driver-'+label+'.log')).open('w') as f:
  cmd=[sys.executable,str(Path(__file__).with_name('benchmark.py')),'--workspace',str(WS),'--output',str(out),'--label',label,'--builder',BUILDER,'--generator',GENERATOR,'--build-type',BUILD_TYPE,'--platform',PLATFORM]
  if clean:cmd+=['--clean']
  subprocess.run(cmd,check=True,stdout=f,stderr=subprocess.STDOUT)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
try:
 probe.write_text('int32 value\ngeometry_msgs/Vector3 direction\ndrdds/JointsData joints\n')
 nested.write_text('drdds/S10BuildProbe[] probes\n')
 service.write_text('drdds/S10BuildNested request_data\n---\nbool accepted\n')
 build('added-message')
 generated=DRDDS_BUILD/'rosidl_generator_cpp/drdds/msg/detail/s10_build_probe__struct.hpp'
 assert generated.exists() and 'direction' in generated.read_text();results['add_message']=True
 results['nested_message_and_service']=True
 probe.write_text('int32 value\ngeometry_msgs/Vector3 direction\ndrdds/JointsData joints\nuint64 extra\n')
 build('modified-message');assert 'extra' in generated.read_text();results['modify_message']=True
 generated.unlink();build('deleted-generated-header');assert generated.exists();results['deleted_header_recovered']=True
 c_header=DRDDS_BUILD/'rosidl_generator_c/drdds/msg/detail/s10_build_probe__functions.h'
 c_header.unlink();generated.unlink()
 build('deleted-c-and-cpp-headers')
 assert c_header.exists() and generated.exists();results['deleted_c_and_cpp_headers_recovered']=True
finally:
 for source in (service,nested,probe):source.unlink(missing_ok=True)
 build('removed-message')
 data=(DRDDS_BUILD/'rosidl_generator_cpp__arguments.json').read_text()
 assert all(name not in data for name in ('S10BuildProbe','S10BuildNested','S10BuildService'))
 results['remove_message_from_generation']=True
 # ROSIDL does not prune stale installed files on message removal; a clean
 # rebuild, as for the bounty full-build test, restores the original manifest.
 build('restore-clean',True)
built=SDK_BUILD/'rl_deploy'
EXE.write_bytes(built.read_bytes())
blob=bytearray(EXE.read_bytes());blob[-1]^=1;EXE.write_bytes(blob)
t=int(time.time());os.utime(EXE,(t,t));os.utime(built,(t,t))
assert EXE.stat().st_size==built.stat().st_size and sha(EXE)!=sha(built)
subprocess.run(['cmake','--install',str(BUILD)],stdout=subprocess.DEVNULL,check=True)
assert sha(EXE)==sha(built);results['same_second_same_size_install_repaired']=True
stage=out/'stage';stage.mkdir(exist_ok=True)
subprocess.run(['cmake','--install',str(BUILD),'--strip'],env=dict(os.environ,DESTDIR=str(stage)),stdout=subprocess.DEVNULL,check=True)
staged=stage/str(EXE).lstrip('/')
assert staged.exists() and staged.stat().st_size<built.stat().st_size
assert sha(EXE)==sha(built);results['destdir_strip_preserves_live_install']=True
(out/'result.json').write_text(json.dumps(results,indent=2));print(results)
