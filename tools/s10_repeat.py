#!/usr/bin/env python3
"""Consecutive clean ARM64 builds in a sourced Jazzy environment.

No robot process is launched. Build and installation are included in timing.
Only workspace setup, result collection and disposal occur between runs.
"""
import argparse
import json
import os
from pathlib import Path
import platform
import shutil
import statistics
import tempfile
from s10_bench import build, copy_sources, objects, tool_versions


def audit(workspace, prefix):
    flags = {str(p.relative_to(workspace)): p.read_text()
             for p in (workspace / "build").rglob("flags.make")}
    built = sorted(objects(workspace))
    prefix.with_suffix(".flags.json").write_text(json.dumps(flags, indent=2) + "\n")
    prefix.with_suffix(".objects.json").write_text(json.dumps(built, indent=2) + "\n")
    sdk = [line.split() for name, content in flags.items()
           if "/s10_stage/" in name or "/s10_sdk_deploy/" in name
           for line in content.splitlines() if line.startswith("CXX_FLAGS =")]
    if len(sdk) < 6 or not all({"-DNDEBUG", "-fPIC"} <= set(f) and
                               [v for v in f if v.startswith("-O")][-1:] == ["-O3"] for f in sdk):
        raise RuntimeError(f"Unexpected SDK flags in {prefix}")
    for target in ("interface", "s10_gamepad", "s10_controller", "s10_channels", "rl_deploy"):
        if not any(f"CMakeFiles/{target}.dir/" in filename for filename in built):
            raise RuntimeError(f"{target} was not compiled")
    if (workspace / "src/S10_sdk_deploy/components/transport.cpp").exists():
        if not any("s10_transport.dir/" in filename for filename in built):
            raise RuntimeError("Missing ROS transport object")
    if not (workspace / "install/drdds/share/drdds/package.xml").is_file():
        raise RuntimeError("Missing installed drdds manifest")
    if not (workspace / "install/s10_sdk_deploy/share/s10_sdk_deploy/package.xml").is_file():
        raise RuntimeError("Missing installed SDK manifest")
    return len(built)


def source_snapshot(root):
    """Detect writes to the source tree, including untracked build products."""
    result = {}
    for path in root.rglob("*"):
        info = path.lstat()
        result[path.relative_to(root)] = (info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns)
    return result


def summarize(results):
    times = [r["seconds"] for r in results]
    cpu = [r["metrics"]["cpu_seconds"] for r in results]
    return dict(p95_seconds=sorted(times)[(95 * len(times) - 1) // 100],
                median_seconds=statistics.median(times),
                median_cpu_seconds=statistics.median(cpu),
                min_seconds=min(times), max_seconds=max(times),
                at_most_3_8=sum(t <= 3.8 for t in times),
                at_most_4_38=sum(t <= 4.38 for t in times),
                all_at_most_4_38=max(times) <= 4.38)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--runs", type=int, default=20)
    parser.add_argument("--jobs", type=int, default=4, help="Make workers, held constant across all runs")
    parser.add_argument("--same-source", action="store_true",
                        help="Keep only the verified source tree between full builds")
    parser.add_argument("--compare-with", type=Path,
                        help="Alternate a previous optimized workspace with this one in ABBA order")
    args = parser.parse_args()
    if args.compare_with and (args.same_source or args.runs % 4):
        parser.error("ABBA needs clean workspaces and a multiple of four runs")
    if min(args.runs, args.jobs) < 1:
        parser.error("runs and jobs must be positive")
    if platform.machine() != "aarch64":
        parser.error("Run this ARM benchmark in an aarch64 Linux environment")
    dest = args.output.resolve()
    dest.mkdir(parents=True)
    source = Path(__file__).resolve().parents[1]
    command = ["colcon", "build", "--packages-up-to", "s10_sdk_deploy",
               "--cmake-args", "-DBUILD_PLATFORM=arm"]
    settings = dict(MAKEFLAGS=f"-j{args.jobs}", CMAKE_BUILD_PARALLEL_LEVEL=str(args.jobs),
                    CCACHE_DISABLE="1", CMAKE_GENERATOR="Unix Makefiles")
    results = []
    with tempfile.TemporaryDirectory(prefix="s10-repeat-") as tmp:
        ws = Path(tmp) / "ws"
        defaults = Path(tmp) / "defaults.yaml"
        defaults.write_text("{}\n")
        env = dict(os.environ, **settings, COLCON_DEFAULTS_FILE=str(defaults))
        if args.same_source:
            copy_sources(source, ws)
            original = source_snapshot(ws / "src")
        for number in range(1, args.runs + 1):
            reference = args.compare_with and (number - 1) % 4 in (0, 3)
            if not args.same_source:
                if ws.exists():
                    raise RuntimeError("A clean workspace is required")
                copy_sources(args.compare_with.resolve() if reference else source, ws)
            if {p.name for p in ws.iterdir()} != {"src"}:
                raise RuntimeError("Unexpected files in the clean workspace")
            prefix = dest / f"clean-{number}"
            result = build(ws, command, env, prefix)
            result["objects"] = audit(ws, prefix)
            if args.compare_with:
                result["variant"] = "reference" if reference else "candidate"
            results.append(result)
            if args.same_source:
                if source_snapshot(ws / "src") != original:
                    raise RuntimeError("The source tree changed during compilation")
                for name in ("build", "install", "log"):
                    shutil.rmtree(ws / name)
            else:
                shutil.rmtree(ws)
    report = dict(same_source=args.same_source, command=command, settings=settings,
                  tools=tool_versions(), runs=results)
    if args.compare_with:
        report["comparison"] = {
            label: summarize([r for r in results if r["variant"] == label])
            for label in ("reference", "candidate")}
        print("ABBA comparison", json.dumps(report["comparison"], indent=2))
    else:
        report.update(summarize(results))
        print(f"At most 4.38 seconds: {report['at_most_4_38']}/{len(results)}. "
              f"Median {report['median_seconds']:.3f} s, worst {report['max_seconds']:.3f} s, "
              f"median CPU {report['median_cpu_seconds']:.3f} s.")
    (dest / "summary.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
