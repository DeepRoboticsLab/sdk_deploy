#!/usr/bin/env python3
"""Compare S10PolicyRunner outputs before and after the benchmark's gain edit.

Use original, unedited SDK workspaces. Run independently after timing builds.
No ROS graph, network or robot is involved. The test compiles a separate probe
against each version's policy sources and bundled ONNX Runtime on native Linux.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from s10_bench import edit_gains

SDK = Path("src/S10_sdk_deploy")
FRAME = struct.Struct("=80f")
STEPS = 200
GAINS = {
    "default": ((80, 80, 80, 0), (2, 2, 2, 0.8)),
    "edited": ((81, 81, 81, 0), (2.1, 2.1, 2.1, 0.85)),
}


def probe(root, platform, mode, scratch):
    source = root / SDK
    policy = scratch / SDK / "run_policy"
    shutil.copytree(source / "run_policy", policy)
    if mode == "edited":
        edit_gains(scratch)
    ort = source / "third_party/onnxruntime" / platform
    includes = [policy, source / "include/types", source / "include/utils",
                source / "third_party/eigen", ort / "include"]
    sources = [HERE / "policy_probe.cpp"]
    if (policy / "policy_gains.cpp").is_file():
        sources.append(policy / "policy_gains.cpp")
    exe = scratch / "probe"
    trace = scratch / "actions.bin"
    subprocess.run(["c++", "-std=c++17", "-O3", "-DNDEBUG", "-fPIC", "-pthread",
                    *("-I" + str(d) for d in includes), *sources,
                    "-L" + str(ort / "lib"), "-Wl,-rpath," + str(ort / "lib"),
                    "-lonnxruntime", "-o", exe], check=True)
    subprocess.run([exe, source / "policy/policy.onnx", trace], check=True, timeout=90)
    frames = list(FRAME.iter_unpack(trace.read_bytes()))
    if len(frames) != STEPS or frames[150][32:64] == frames[-1][32:64]:
        raise ValueError("Missing or constant steady-state action trace")
    kp, kd = GAINS[mode]
    for step, frame in enumerate(frames):
        for j in range(16):
            p = kp[j % 4] * (0.2 + 0.8 * step / 150 if step < 150 else 1)
            d = kd[j % 4] * (1.5 if step < 150 else 1)
            if abs(frame[j] - p) > 1e-5 or abs(frame[16 + j] - d) > 1e-6:
                raise ValueError(f"{root} {mode} frame {step} joint {j}: "
                                 f"kp/kd = {frame[j]}, {frame[16 + j]}, expected {p}, {d}")
    return frames


def max_delta(left, right, offset=0):
    return max(abs(a - b) for x, y in zip(left, right)
               for a, b in zip(x[offset:], y[offset:]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--platform", choices=["arm", "x86"], required=True)
    args = parser.parse_args()
    roots = {"baseline": args.baseline.resolve(), "candidate": args.candidate.resolve()}
    if (roots["baseline"] / SDK / "run_policy/policy_gains.cpp").exists() or not (
            roots["candidate"] / SDK / "run_policy/policy_gains.cpp").is_file():
        raise ValueError("Expected the original header-only baseline and an optimized candidate")
    models = {hashlib.sha256((r / SDK / "policy/policy.onnx").read_bytes()).hexdigest()
              for r in roots.values()}
    if len(models) != 1:
        raise ValueError("Policy models differ")
    results = {"model_sha256": models.pop(), "platform": args.platform,
               "frames_per_variant": STEPS, "joints": 16, "variants": {}}
    traces = {}
    for version, root in roots.items():
        for mode in GAINS:
            with tempfile.TemporaryDirectory(prefix="s10-check-") as tmp:
                frames = probe(root, args.platform, mode, Path(tmp))
            traces[version, mode] = frames
            results["variants"][f"{version}_{mode}"] = {
                str(i): {"kp": frames[i][:4], "kd": frames[i][16:20]}
                for i in (0, 149, 150)
            }

    differences = {mode: max_delta(traces["baseline", mode], traces["candidate", mode])
                   for mode in GAINS}
    # Gain changes must leave position, velocity, and feed-forward torque intact.
    for version in roots:
        differences[version + "_non_gain"] = max_delta(
            traces[version, "default"], traces[version, "edited"], 32)
    results["max_absolute_differences"] = differences
    results["passed"] = max(differences.values()) <= 1e-6
    print(json.dumps(results, indent=2))
    return 0 if results["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
