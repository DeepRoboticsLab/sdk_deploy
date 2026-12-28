"""Compare the offline native harness with the companion Python bridge."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True)
p.add_argument('--policy',type=Path,required=True);p.add_argument('--trace',type=Path,required=True)
p.add_argument('--output',type=Path,required=True);a=p.parse_args()
sys.path[:0]=[str(a.workspace),str(a.workspace/'round112')]
from recovery_bridge import RecoveryBridge
bridge=RecoveryBridge(a.policy);dimension=int(bridge.session.get_inputs()[0].shape[-1])
assert dimension in [76,589]
rows=np.loadtxt(a.trace,delimiter=',');assert rows.shape==(600,1+dimension+32),rows.shape
robot_to_policy=np.array([0,1,2,4,5,6,8,9,10,12,13,14,3,7,11,15]);policy_to_robot=np.argsort(robot_to_policy)
default=np.array([.05,-.35,.65,-.05,-.35,.65,.05,.35,-.65,-.05,.35,-.65,0.,0.,0.,0.])
scale=np.array([.125,.25,.25]*4+[5.]*4)
state_error=0.;target_error=0.
for row in rows:
    step=int(row[0]);t=step*.02;full=row[1:1+dimension].astype(np.float32);current=full[-76:]
    angle=.02*np.sin(t*.3);roll=.15 if 220<=step<280 or 420<=step<480 else (.36 if 280<=step<310 else 0.)
    yaw=np.array([[np.cos(angle),-np.sin(angle),0.],[np.sin(angle),np.cos(angle),0.],[0.,0.,1.]])
    rotation=yaw@np.array([[1.,0.,0.],[0.,np.cos(roll),-np.sin(roll)],[0.,np.sin(roll),np.cos(roll)]])
    bridge.set_orientation(rotation);bridge.set_torques((np.arange(16)*.2)[robot_to_policy])
    action=bridge(current[:57],t)
    state_error=max(state_error,float(np.abs(full-bridge.last_input).max()))
    action*=min(1.,step/150.);target=default+action*scale
    native=row[1+dimension:].reshape(16,2)
    for robot in range(16):
        policy=policy_to_robot[robot]
        expected=target[policy] if robot%4!=3 else action[policy]*5.
        actual=native[robot,0 if robot%4!=3 else 1]
        target_error=max(target_error,abs(actual-expected))
assert state_error<2e-5 and target_error<2e-4,(state_error,target_error)
if dimension==589:
    assert rows[255,1+dimension-76+58]==0.,'Persistent Y tilt recovery'
    assert rows[495,1+dimension-76+58]==0.,'Persistent yaw tilt recovery'
result={'input_dimension':dimension,'samples':600,'state_max_abs_error':state_error,'target_max_abs_error':target_error,
    'robot_connected':False,'temperature_measured':False}
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2))
print(json.dumps(result))
