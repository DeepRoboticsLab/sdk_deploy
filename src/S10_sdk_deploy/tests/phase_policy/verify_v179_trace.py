"""Compare a freshly compiled native trace with published synthetic SDK replay."""
import sys,json,numpy as np
rows=np.loadtxt(sys.argv[1],delimiter=',');reference=np.load(sys.argv[2]);assert rows.shape==(12200,622)
state_error=float(np.abs(rows[:,1:590]-reference['inputs']).max())
matrix=rows[:,590:].reshape(-1,16,2);targets=np.stack([matrix[:,i,0 if i%4!=3 else 1] for i in range(16)],axis=1)
target_error=float(np.abs(targets-reference['targets']).max())
r={'frames':len(rows),'state_max_abs_error':state_error,'target_max_abs_error':target_error,'pass':state_error<1.e-5 and target_error<2.e-5,'robot_connected':False};print(json.dumps(r,indent=2));assert r['pass']
