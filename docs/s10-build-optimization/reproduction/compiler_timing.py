#!/usr/bin/env python3
"""Diagnostic launcher; never used in formal benchmark numbers."""
import json,os,subprocess,sys,time
s=time.monotonic();p=subprocess.run(sys.argv[1:]);e=time.monotonic()
row={'start':s,'end':e,'wall':e-s,'command':sys.argv[1:],'returncode':p.returncode}
with open(os.environ['S10_COMPILE_TIMING_LOG'],'a') as f:f.write(json.dumps(row)+'\n')
sys.exit(p.returncode)
