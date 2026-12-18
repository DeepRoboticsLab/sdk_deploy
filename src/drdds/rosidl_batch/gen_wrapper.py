#!/usr/bin/python3
"""Batch-generation wrapper for rosidl generator entry points (drdds).

Replaces a generator executable: on the first invocation for a build dir it
runs the in-process batch generator (all 10 generators for all interfaces at
once); later invocations for the same build dir exit 0 immediately because
their outputs already exist. ANY failure falls back to the original upstream
generator (os.execv of the saved .orig binary).
"""
import os, sys, subprocess
GEN = os.path.basename(sys.argv[0])
ORIG = sys.argv[0] + ".orig"
BATCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "batch_codegen.py")
KNOWN = {"rosidl_generator_type_description","rosidl_generator_c","rosidl_generator_cpp","rosidl_generator_py","rosidl_typesupport_c","rosidl_typesupport_cpp","rosidl_typesupport_fastrtps_c","rosidl_typesupport_fastrtps_cpp","rosidl_typesupport_introspection_c","rosidl_typesupport_introspection_cpp"}
args = sys.argv[1:]
def use_orig():
    os.execv(ORIG, [ORIG] + args)
if GEN not in KNOWN or not os.path.exists(ORIG) or not os.path.exists(BATCH):
    use_orig()
try:
    i = args.index("--generator-arguments-file")
    argfile = args[i+1]
except ValueError:
    use_orig()
build_dir = os.path.dirname(os.path.abspath(argfile))
shimdir = os.path.join(build_dir, ".batch_shim")
key = build_dir.replace("/", "_")
marker = shimdir + "/" + key + ".done"
failed = shimdir + "/" + key + ".failed"
lock = shimdir + "/" + key + ".lock"
os.makedirs(shimdir, exist_ok=True)
if not os.path.exists(marker) and not os.path.exists(failed):
    try:
        fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
        os.close(fd)
        r = subprocess.run([sys.executable, BATCH, "--build-dir", build_dir, "--package-name", "drdds", "--typesupports", "rosidl_typesupport_introspection_c", "--stamp", marker + ".stamp"], capture_output=True, text=True)
        if r.returncode == 0:
            with open(marker, "w") as f: f.write(r.stdout[-2000:])
        else:
            with open(failed, "w") as f: f.write(((r.stderr or "") + (r.stdout or ""))[-2000:])
    except FileExistsError:
        for _ in range(1200):
            if os.path.exists(marker) or os.path.exists(failed): break
            import time; time.sleep(0.5)
if os.path.exists(failed):
    use_orig()
sys.exit(0)
