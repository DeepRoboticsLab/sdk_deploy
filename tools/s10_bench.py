#!/usr/bin/env python3
"""Pair the stock and optimized S10 colcon builds in one disposable workspace.

Run in a shell with only the selected ROS distro sourced. This measures builds;
it never launches rl_deploy. Retained outputs contain modified experimental gains.
"""
import argparse
import difflib
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import statistics
import subprocess
import tempfile
import time

import s10_metrics


def edit_gains(root):
    """Edit exactly the two policy vectors in a disposable workspace."""
    root = Path(root).resolve()
    folder = root / "src/S10_sdk_deploy/run_policy"
    path = folder / "policy_gains.cpp"
    if path.is_file():
        pairs = [("kp[4] = {80, 80, 80, 0.}", "kp[4] = {81, 81, 81, 0.}"),
                 ("kd[4] = {2, 2, 2, 0.8}", "kd[4] = {2.1f, 2.1f, 2.1f, 0.85f}")]
    else:
        path = folder / "s10_policy_runner.hpp"
        pairs = [("kp_ = Vec4f(80, 80, 80, 0.)", "kp_ = Vec4f(81, 81, 81, 0.)"),
                 ("kd_ = Vec4f(2, 2, 2, 0.8)", "kd_ = Vec4f(2.1, 2.1, 2.1, 0.85)")]
    path.resolve().relative_to(root)  # Never edit a symlink pointing outside the copy.
    original = edited = path.read_bytes().decode()
    for old, new in pairs:
        if edited.count(old) != 1:
            raise ValueError(f"Expected exactly one {old!r} in {path}")
        edited = edited.replace(old, new)
    path.write_bytes(edited.encode())
    name = path.relative_to(root).as_posix()
    return "".join(difflib.unified_diff(original.splitlines(True), edited.splitlines(True),
                                        "a/" + name, "b/" + name))


def copy_sources(source, workspace):
    for package in ("drdds", "S10_sdk_deploy"):
        src = source / "src" / package
        shutil.copytree(src, workspace / "src" / package, symlinks=True,
                        ignore=shutil.ignore_patterns(".git", "__pycache__"))


def objects(workspace):
    build = workspace / "build"
    return {str(p.relative_to(build)): p.stat().st_mtime_ns for p in build.rglob("*.o")}


def installed_hash(workspace):
    binary = workspace / "install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy"
    return hashlib.sha256(binary.read_bytes()).hexdigest()


def tool_versions():
    versions = {}
    for name in ("cmake", "make", "gcc", "g++", "aarch64-linux-gnu-g++"):
        if shutil.which(name):
            text = subprocess.check_output([name, "--version"], text=True)
            versions[name] = text.splitlines()[0]
    return versions


def build(ws, command, env, out):
    print(f"{out.name} ...", flush=True)
    with out.with_suffix(".log").open("wb") as log:
        before = s10_metrics.counters()
        started = time.time()
        start = time.monotonic()
        result = subprocess.run(command, cwd=ws, env=env, stdout=log, stderr=subprocess.STDOUT)
        duration = time.monotonic() - start
        metrics = s10_metrics.delta(before, started, duration)
    # Include colcon's per-package stdout, stderr and actual build commands.
    if (ws / "log/latest_build").is_dir():
        shutil.copytree(ws / "log/latest_build", out)
    result.check_returncode()
    print(f"{out.name} {duration:.3f} s", flush=True)
    return {"seconds": duration, "metrics": metrics, "rl_deploy_sha256": installed_hash(ws)}


def measure(source, ws, prefix, command, env):
    copy_sources(source, ws)
    full = build(ws, command, env, prefix.with_name(prefix.name + "-full"))
    flags = {str(p.relative_to(ws)): p.read_text() for p in (ws / "build").rglob("flags.make")}
    prefix.with_suffix(".flags.json").write_text(json.dumps(flags, indent=2) + "\n")
    before = objects(ws)
    prefix.with_suffix(".diff").write_text(edit_gains(ws))
    inc = build(ws, command, env, prefix.with_name(prefix.name + "-incremental"))
    after = objects(ws)
    rebuilt = sorted(k for k, t in after.items() if before.get(k) != t)
    prefix.with_suffix(".objects.json").write_text(json.dumps({
        "full": sorted(before), "incremental": rebuilt}, indent=2) + "\n")
    if (source / "src/S10_sdk_deploy/run_policy/policy_gains.cpp").is_file():
        if len(rebuilt) != 1 or not rebuilt[0].endswith("/policy_gains.cpp.o"):
            raise RuntimeError(f"Unexpected objects rebuilt in candidate: {rebuilt}")
    if not rebuilt:
        raise RuntimeError(f"{prefix.name}: no object rebuilt after editing gains")
    if full["rl_deploy_sha256"] == inc["rl_deploy_sha256"]:
        raise RuntimeError(f"{prefix.name}: installed rl_deploy did not change after editing gains")
    if (source / "src/S10_sdk_deploy/run_policy/policy_gains.cpp").is_file():
        validator = Path(__file__).parent / "s10_check/elf_gains.py"
        elf = subprocess.check_output(["python3", str(validator), "--expect", "edited", str(ws)])
        if json.loads(elf)["sha256"] != inc["rl_deploy_sha256"]:
            raise ValueError("ELF does not match the timed installation")
        prefix.with_suffix(".elf.json").write_bytes(elf)
    return {"full": full, "incremental": inc, "rebuilt": rebuilt}


def report(output, context, rounds):
    lines = ["# S10 build timings", "",
             "Build timings only. No runtime, hardware or official acceptance claim.", "",
             f"`{' '.join(context['command'])}`", "",
             f"{context['machine']}, ROS 2 {context['ros']}, {context['jobs']} jobs, "
             "ccache disabled. Ordinary OS file cache retained.", "",
             "| Round | First | Build | Stock (s) | Candidate (s) | Candidate / stock |",
             "| --- | --- | --- | ---: | ---: | ---: |"]
    summary = {}
    for kind, official, goal in (("full", .20, .15), ("incremental", .10, .05)):
        ratios = []
        for i, pair in enumerate(rounds, 1):
            a = pair["baseline"][kind]["seconds"]
            b = pair["candidate"][kind]["seconds"]
            ratios.append(b / a)
            lines.append(f"| {i} | {next(iter(pair))} | {kind} | {a:.3f} | {b:.3f} | {b/a:.2%} |")
        median = statistics.median(ratios)
        summary[kind] = {"ratios": ratios, "median_ratio": median,
                         "official_limit": official, "internal_limit": goal,
                         "median_within_official_limit": median <= official,
                         "all_within_official_limit": max(ratios) <= official,
                         "median_within_internal_limit": median <= goal}
    for kind, row in summary.items():
        lines += ["", f"- {kind} paired median **{row['median_ratio']:.2%}**. "
                  f"Official limit {row['official_limit']:.0%}, internal goal {row['internal_limit']:.0%}."]
    lines += ["", "See summary.json, *.diff, *.objects.json and the build logs for each run.",
              "Retained workspaces have edited gains and relocated paths. Do not deploy them.", ""]
    (output / "summary.md").write_text("\n".join(lines))
    data = dict(context, rounds=rounds, summary=summary)
    (output / "summary.json").write_text(json.dumps(data, indent=2) + "\n")
    print("\n".join(lines), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ("baseline", "candidate", "output"):
        parser.add_argument("--" + flag, type=Path, required=True)
    parser.add_argument("--platform", choices=("arm", "x86"), default="arm")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--rest-seconds", type=int, default=0,
                        help="Same idle interval before each clean workspace, outside colcon timing")
    parser.add_argument("--scratch", type=Path, default=Path(tempfile.gettempdir()))
    parser.add_argument("--keep-last", action="store_true",
                        help="Save final edited copies in OUTPUT/{baseline,candidate}-ws for inspection")
    args = parser.parse_args()
    if args.rest_seconds < 0:
        parser.error("rest-seconds must be nonnegative")
    if min(args.jobs, args.rounds) < 1:
        parser.error("jobs and rounds must be positive")
    sources = {"baseline": args.baseline.resolve(), "candidate": args.candidate.resolve()}
    output, scratch = args.output.resolve(), args.scratch.resolve()
    for source in sources.values():
        if not (source / "src/S10_sdk_deploy").is_dir() or not (source / "src/drdds").is_dir():
            parser.error(f"{source} must contain src/S10_sdk_deploy and src/drdds")
        for dest in (output, scratch):
            if source == dest or source in dest.parents:
                parser.error("Keep output and scratch outside both source roots")
    if not scratch.is_dir() or output.exists():
        parser.error("scratch must already exist and output must be a new directory")
    command = ["colcon", "build", "--packages-up-to", "s10_sdk_deploy",
               "--cmake-args", "-DBUILD_PLATFORM=" + args.platform]
    settings = {"MAKEFLAGS": f"-j{args.jobs}", "CMAKE_BUILD_PARALLEL_LEVEL": str(args.jobs),
                "CCACHE_DISABLE": "1", "CMAKE_GENERATOR": "Unix Makefiles"}
    output.mkdir(parents=True)
    with tempfile.TemporaryDirectory(prefix="s10-", dir=scratch) as tmp:
        ws = Path(tmp) / "ws"
        defaults = Path(tmp) / "defaults.yaml"
        defaults.write_text("{}\n")
        env = dict(os.environ, **settings, COLCON_DEFAULTS_FILE=str(defaults))
        context = {"command": command, "settings": settings, "jobs": args.jobs,
                   "rest_seconds_before_full": args.rest_seconds,
                   "tools": tool_versions(), "planned_rounds": args.rounds,
                   "machine": platform.machine(), "ros": env.get("ROS_DISTRO", "unspecified"),
                   "workspace": str(ws), "sources": {k: str(v) for k, v in sources.items()}}
        (output / "environment.json").write_text(json.dumps(context, indent=2) + "\n")
        rounds = []
        for i in range(args.rounds):
            pair = {}
            order = list(sources)
            if i % 2:
                order.reverse()
            for name in order:
                prefix = output / f"round-{i+1}-{name}"
                if args.rest_seconds:
                    time.sleep(args.rest_seconds)
                pair[name] = measure(sources[name], ws, prefix, command, env)
                if args.keep_last and i == args.rounds - 1:
                    shutil.move(str(ws), str(output / (name + "-ws")))
                else:
                    shutil.rmtree(ws)
            rounds.append(pair)
            report(output, context, rounds)


if __name__ == "__main__":
    main()
