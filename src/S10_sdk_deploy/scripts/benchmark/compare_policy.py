#!/usr/bin/env python3
"""Compare ONNX controller actions for identical observations, without ROS or motors."""
import argparse
import hashlib
import shlex
import subprocess
from array import array
from pathlib import Path


def run(command):
    print("$", shlex.join(map(str, command)), flush=True)
    subprocess.run(command, check=True)


def trace(workspace, platform):
    sdk = workspace / "src/S10_sdk_deploy"
    ort = sdk / "third_party/onnxruntime" / platform
    test, output = workspace / "policy_trace", workspace / "actions.bin"
    cmd = ["g++", "-std=gnu++17", "-w", "-O3", "-DNDEBUG", "-fPIC",
           "-I", sdk / "include/types", "-I", sdk / "include/utils", "-I", sdk / "run_policy",
           "-I", sdk / "third_party/eigen", "-I", ort / "include", Path(__file__).with_name("policy_trace.cpp")]
    gains = sdk / "run_policy/policy_gains.cpp"
    if gains.exists():
        cmd.append(gains)
    run([*cmd, "-L", ort / "lib", "-Wl,-rpath," + str(ort / "lib"), "-lonnxruntime", "-o", test])
    run([test, sdk / "policy/policy.onnx", output])
    data = output.read_bytes()
    if len(data) != 400 * 16 * 5 * 4:
        raise ValueError("Incomplete trace")
    print("actions.bin SHA256", hashlib.sha256(data).hexdigest())
    return array("f", data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pair", type=Path, help="Directory containing baseline/ and optimized/")
    parser.add_argument("--platform", choices=["x86", "arm"], default="x86")
    args = parser.parse_args()
    old, new = (trace(args.pair.resolve() / name, args.platform) for name in ("baseline", "optimized"))
    deviation = max(abs(a - b) for a, b in zip(old, new))
    if deviation > 1e-6:
        raise ValueError(f"Action mismatch: max_abs_error={deviation}")
    print(f"PASS 2 episodes x 200 frames x 16 joints x 5 fields, max_abs_error={deviation}")
