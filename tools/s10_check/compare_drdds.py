#!/usr/bin/env python3
"""Compare two installed drdds packages on Linux after sourcing the ROS underlay.

Pass the baseline and candidate workspace roots or isolated install/drdds
prefixes. Each serialization probe runs in a fresh process, without a ROS node.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
import sys


def prefix(root):
    for path in (root / "install/drdds", root / "drdds", root):
        if (path / "share/drdds/package.xml").is_file():
            return path.resolve()
    raise ValueError(f"No installed drdds package under {root}")


def files(root):
    return {p.relative_to(root) for p in root.rglob("*") if p.is_file() or p.is_symlink()}


def generated_files(workspace):
    root = workspace.resolve() / "build/drdds"
    if (root / "ros/rosidl_adapter").is_dir():
        root = root / "ros"
    extensions = {".c", ".cpp", ".h", ".hpp", ".idl", ".json", ".py", ".rs", ".toml"}
    return {path.relative_to(root): path.read_bytes()
            for path in root.glob("rosidl_*/drdds/**/*") if path.suffix in extensions and path.is_file()}


def symbols(path):
    result = subprocess.check_output(
        ["nm", "-D", "--defined-only", "--format=posix", path], text=True)
    return Counter(tuple(line.split()[:2]) for line in result.splitlines())


def round_trip(root):
    import drdds.msg as msg
    import drdds.srv as srv
    from rclpy.serialization import deserialize_message, serialize_message
    from rclpy.type_support import check_for_type_support

    if root not in Path(msg.__file__).parents or root not in Path(srv.__file__).parents:
        raise RuntimeError(f"Loaded the wrong Python bindings for {root}")
    package = root / "share/drdds"
    types = [getattr(msg, p.stem) for p in sorted(package.glob("msg/*.msg"))]
    services = sorted(package.glob("srv/*.srv"))
    if len(types) != 20 or len(services) != 1:
        raise ValueError("Expected 20 messages and one service")
    for service in services:
        cls = getattr(srv, service.stem)
        check_for_type_support(cls)
        types.extend((cls.Request, cls.Response))
        event = getattr(srv, service.stem + "_Event", None)
        if event:
            types.append(event)
    for cls in types:
        check_for_type_support(cls)
        src = cls()
        if cls is msg.BatteryData:
            src.data = [msg.BatteryDataValue(voltage=1234, battery_temperature=[1.5, 2.5])]
        if deserialize_message(serialize_message(src), cls) != src:
            raise ValueError(f"{cls.__name__} failed round-trip under {root}")
    print(len(types))


def probe(root):
    env = os.environ.copy()
    python_path, = [p.parent for p in (root / "lib").glob("python*/site-packages/drdds")]
    for key, folder in (("PYTHONPATH", python_path), ("LD_LIBRARY_PATH", root / "lib"),
                        ("AMENT_PREFIX_PATH", root)):
        env[key] = os.pathsep.join(filter(None, (str(folder), env.get(key))))
    return int(subprocess.check_output(
        [sys.executable, "-B", __file__, "--probe", root], env=env, text=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    left, right = prefix(args.baseline), prefix(args.candidate)
    if left == right:
        raise ValueError("The two installation prefixes must be different")
    original, new = files(left), files(right)
    if original != new:
        raise ValueError(f"Missing paths {sorted(original - new)}, extra paths {sorted(new - original)}")
    sources, actual = generated_files(args.baseline), generated_files(args.candidate)
    if (args.baseline / "build/drdds").is_dir() and not sources:
        raise ValueError("No generated ROSIDL files found in the baseline build")
    if sources != actual:
        changed = [str(k) for k in sources.keys() | actual.keys() if sources.get(k) != actual.get(k)]
        raise ValueError(f"Generated files differ: {changed}")
    exports = {}
    checked = 0
    for path in sorted(original):
        if path.suffix in {".h", ".hpp", ".msg", ".srv", ".idl", ".json"}:
            if (left / path).read_bytes() != (right / path).read_bytes():
                raise ValueError(f"Interface contents differ in {path}")
            checked += 1
        if path.suffix == ".so":
            old, current = symbols(left / path), symbols(right / path)
            if old != current:
                raise ValueError(f"{path} missing {old - current}, extra {current - old}")
            exports[str(path)] = sum(old.values())
    if not exports or not all(exports.values()):
        raise ValueError("Missing shared libraries or exported symbols")
    results = {"baseline": probe(left), "candidate": probe(right)}
    if results["baseline"] != results["candidate"]:
        raise ValueError(f"Different serialization test counts {results}")
    print(json.dumps({"passed": True, "identical_generated_files": len(sources), "installed_paths": len(original),
                      "identical_interface_files": checked, "shared_libraries": len(exports),
                      "exported_symbols": sum(exports.values()), "per_library": exports,
                      "serialization_round_trips": results}, indent=2))


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--probe":
        round_trip(Path(sys.argv[2]))
    else:
        main()
