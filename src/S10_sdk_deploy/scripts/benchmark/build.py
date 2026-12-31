#!/usr/bin/env python3
"""Measure clean and gains-only builds in fresh source copies. No checkout or cleanup."""
import argparse
import difflib
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import statistics
import subprocess
import time

ROOT = Path(__file__).resolve().parents[4]
SDK = Path("src/S10_sdk_deploy")
PKG = "s10_sdk_deploy"
BASE = "603206852b92bdc9c7214ce55c9b5b28efe434b5"


def run(cmd, cwd, log):
    print(f"cd {cwd}\n$ {shlex.join(map(str, cmd))}", file=log, flush=True)
    start = time.perf_counter()
    subprocess.run(cmd, cwd=cwd, stdout=log, stderr=subprocess.STDOUT, check=True)
    seconds = time.perf_counter() - start
    print(f"elapsed_seconds={seconds:.6f}", file=log, flush=True)
    return seconds


def snapshot(dest, baseline):
    dest.mkdir(parents=True)
    if baseline:
        with subprocess.Popen(["git", "archive", BASE, "--", "src/drdds", str(SDK)],
                              cwd=ROOT, stdout=subprocess.PIPE) as archive:
            subprocess.run(["tar", "-xf", "-"], cwd=dest, stdin=archive.stdout, check=True)
        if archive.returncode:
            raise RuntimeError("git archive failed. Fetch the baseline commit first.")
    else:
        for folder in (SDK, Path("src/drdds")):
            shutil.copytree(ROOT / folder, dest / folder, symlinks=True,
                            ignore=shutil.ignore_patterns("__pycache__", "build", "install", "log"))
    with (dest / "sources.sha256").open("w") as out:
        for file in sorted((dest / "src").rglob("*")):
            if file.is_file() and file.suffix in (".cpp", ".h", ".hpp", ".msg", ".srv", ".onnx", ".xml", ".txt"):
                print(hashlib.sha256(file.read_bytes()).hexdigest(), file.relative_to(dest), file=out)


def change_gains(ws, baseline):
    if baseline:
        path = SDK / "run_policy/s10_policy_runner.hpp"
        changes = [("Vec4f(80, 80, 80, 0.)", "Vec4f(81, 81, 81, 0.)"),
                   ("Vec4f(2, 2, 2, 0.8)", "Vec4f(2.1, 2.1, 2.1, 0.85)")]
    else:
        path = SDK / "run_policy/policy_gains.cpp"
        changes = [("{80, 80, 80, 0}", "{81, 81, 81, 0}"),
                   ("{2, 2, 2, 0.8f}", "{2.1f, 2.1f, 2.1f, 0.85f}")]
    source = ws / path
    original = modified = source.read_text()
    for old, new in changes:
        if original.count(old) != 1:
            raise ValueError(f"Unexpected default in {source}: {old}")
        modified = modified.replace(old, new)
    source.write_text(modified)
    diff = difflib.unified_diff(original.splitlines(True), modified.splitlines(True),
                                f"a/{path}", f"b/{path}")
    (ws / "gains.diff").write_text("".join(diff))


def objects(ws):
    return {str(f.relative_to(ws)): f.stat().st_mtime_ns for f in (ws / "build").rglob("*.o")}


def measure(ws, name, scope, flags, jobs):
    def build(phase):
        with (ws / f"{phase}.log").open("w") as log:
            if scope == "workspace":
                total = run(["colcon", "build", "--base-paths", "src", "--packages-up-to", PKG,
                             "--event-handlers", "console_direct+", "--cmake-args", *flags], ws, log)
                events = (ws / "log/latest_build/events.log").read_text()
                matches = re.findall(r"^\[([0-9.]+)\] \(s10_sdk_deploy\) Job(Started|Ended):", events, re.M)
                [(start, _), (end, _)] = matches
                print(f"s10_job_seconds={float(end)-float(start):.6f}", file=log)
                return {"workspace": total, "colcon_s10_job": float(end) - float(start)}
            configure = 0.0
            if phase == "full":
                configure = run(["cmake", "-S", SDK, "-B", "build", *flags,
                                 f"-DCMAKE_INSTALL_PREFIX={ws}/install"], ws, log)
            elapsed = run(["cmake", "--build", "build", "--parallel", jobs, "--target", "install"], ws, log)
            return {"sdk": configure + elapsed, "build_install": elapsed}

    if any((ws / d).exists() for d in ("build", "install", "log")):
        raise ValueError(f"Not a fresh build: {ws}")
    full = build("full")
    exe = ws / "install" / (PKG if scope == "workspace" else "") / "lib" / PKG / "rl_deploy"
    shutil.copy2(exe, ws / "rl_deploy.default")
    old = objects(ws)
    change_gains(ws, name == "baseline")
    incremental = build("incremental")
    changed = sorted(path for path, stamp in objects(ws).items() if old.get(path) != stamp)
    expected = "main.cpp.o" if name == "baseline" else "run_policy/policy_gains.cpp.o"
    if len(changed) != 1 or not changed[0].endswith("/" + expected):
        raise AssertionError(f"Unexpected recompilation: {changed}")
    linked = ws / "build" / (PKG if scope == "workspace" else "") / "rl_deploy"
    if exe.read_bytes() == (ws / "rl_deploy.default").read_bytes() or linked.read_bytes() != exe.read_bytes():
        raise AssertionError("Installed binary did not receive the new gains")
    result = dict(full=full, incremental=incremental, rebuilt=changed,
                  full_objects=len(old), **{"binary": str(exe.relative_to(ws))})
    (ws / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(name, result, flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New directory outside src/")
    parser.add_argument("--scope", choices=["workspace", "sdk"], default="workspace")
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--rounds", type=int, default=1)
    parser.add_argument("--platform", choices=["x86", "arm"], default="x86")
    args = parser.parse_args()
    dest = args.output.resolve()
    if ROOT / "src" in (dest, *dest.parents) or min(args.rounds, args.jobs) < 1:
        parser.error("Provide a new output outside src and positive jobs/rounds")
    if args.scope == "sdk" and subprocess.call(["ros2", "pkg", "prefix", "drdds"]):
        parser.error("Source the same drdds underlay for both SDK builds")
    dest.mkdir(parents=True, exist_ok=False)
    (dest / "COLCON_IGNORE").touch()
    jobs = str(args.jobs)
    flags = [f"-DBUILD_PLATFORM={args.platform}", "-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"]
    os.environ.update(CCACHE_DISABLE="1", CMAKE_BUILD_PARALLEL_LEVEL=jobs, MAKEFLAGS=f"-j{jobs}",
                      CMAKE_GENERATOR="Unix Makefiles", LC_ALL="C.UTF-8")
    with (dest / "environment.log").open("w") as log:
        print("baseline", BASE, "\n", args, file=log)
        for key in ("ROS_DISTRO", "AMENT_PREFIX_PATH", "CCACHE_DISABLE", "CMAKE_BUILD_PARALLEL_LEVEL",
                    "MAKEFLAGS", "CMAKE_GENERATOR", "LC_ALL", "CXXFLAGS", "CFLAGS"):
            print(f"{key}={os.environ.get(key, '')}", file=log)
        for cmd in (["cat", "/etc/os-release"], ["uname", "-smr"], ["lscpu"], ["free", "-h"],
                    ["cmake", "--version"], ["make", "--version"], ["g++", "--version"],
                    ["dpkg-query", "-W", "python3-colcon-core", "libjsoncpp-dev",
                     "ros-" + os.environ["ROS_DISTRO"] + "-rclcpp"]):
            run(cmd, dest, log)
    results = []
    for i in range(1, args.rounds + 1):
        pair = dest / f"round-{i}"
        order = ["baseline", "optimized"]
        if i % 2 == 0:
            order.reverse()
        for name in order:
            snapshot(pair / name, name == "baseline")
        results.append({name: measure(pair / name, name, args.scope, flags, jobs) for name in order})
    summary = {}
    for phase, limit in [("full", 0.20), ("incremental", 0.10)]:
        for scope in results[0]["baseline"][phase]:
            old, new = (statistics.median(r[name][phase][scope] for r in results)
                        for name in ("baseline", "optimized"))
            summary[f"{scope}.{phase}"] = {"baseline_s": old, "optimized_s": new,
                                          "ratio": new / old, "limit_s": limit * old,
                                          "pass": new <= limit * old}
    report = json.dumps(dict(medians=summary, rounds=results), indent=2)
    (dest / "summary.json").write_text(report + "\n")
    print(report)


if __name__ == "__main__":
    main()
